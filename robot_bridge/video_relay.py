"""Browser video from the robot's own H.264 stream (VIDEO_SOURCE=rtsp).

Since SDK v1.3.0 the robot encodes its cameras itself and serves them over RTSP
(`rtsp://<robot>:8554/camera1|2`, measured at ~2.8 Mbps H.264 High@3.1). The
older path pulls ~19 Mbit/s of raw JPEG over DDS and re-serves it as MJPEG
(stream_manager.py), which costs most of the bridge's CPU. This one moves no
media through Python at all:

    robot RTSP --> go2rtc on this host --WebRTC--> browser
                   ^ loopback API        ^ handshake forwarded by this module

Three pieces:

- `VideoStreamKeeper` asks the robot (through the SDK) to switch each camera's
  stream on, and switches it on again whenever it goes down. Nothing flows
  until it has.
- `WebRtcSignalProxy` serves `POST /video/{camera}/webrtc` on the same port the
  MJPEG relay used, forwarding the browser's SDP offer to go2rtc and returning
  its answer. A camera named in VIDEO_STABILISE is sent to go2rtc's
  `<camera>_steady` stream (video_stab/steady_stream.py) unless the browser asks
  for `?raw=1`. Only the handshake goes through here; the media then flows straight
  from go2rtc to the browser. go2rtc's own API stays on loopback because it is
  unauthenticated and will add streams -- including `exec:` sources that run
  commands -- for anyone who asks.
- `Go2rtcHealer` restarts go2rtc when its WebRTC route is missing (below),
  so the video comes back by itself -- a remote mission cannot walk blind.
- `Go2rtcFrameSource` gives SNAPSHOT a still from go2rtc (`/api/frame.jpeg`,
  which needs ffmpeg on the host), in the shape snapshots.capture_snapshot reads.
"""
from __future__ import annotations

import asyncio
import logging
import os
import signal
import subprocess
import threading
import time
import urllib.error
import urllib.request
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable, Iterable, Optional, Tuple
from urllib.parse import parse_qs, urlsplit

from clock import utc_now
from snapshots import SnapshotError

logger = logging.getLogger("robot_bridge.video_relay")

CAMERAS = ("front", "back")
# Stream names in deploy/go2rtc.yaml. Kept identical to our camera names so a
# go2rtc URL reads the same as the bridge's.
GO2RTC_STREAMS = {"front": "front", "back": "back"}
# A stabilised camera's go2rtc stream is its name plus this (front_steady,
# back_steady in deploy/go2rtc.yaml): an exec: source running
# video_stab/steady_stream.py, started by go2rtc only while someone watches.
STEADY_SUFFIX = "_steady"

OPEN_RETRY_S = 10.0
# An SDP offer is a few KB; anything far larger is not one.
MAX_OFFER_BYTES = 64 * 1024
# go2rtc answers once it has gathered its own candidates and connected to the
# source -- usually well under a second, longer if the RTSP pull is cold.
SIGNAL_TIMEOUT_S = 10.0
FRAME_TIMEOUT_S = 8.0


class VideoStreamKeeper:
    """Keeps each camera's RTSP stream on for the life of the bridge.

    The SDK restarts a stream that drops, but only for so long: when the robot
    itself reboots, its streaming service comes back after the SDK has already
    retried, and the stream ends in ERROR -- "automatic recovery gave up; call
    open() to try again". That is exactly what happened on 2026-10-23, when both
    robots were powered off overnight and every camera stayed dark afterwards
    because this class used to open each stream once and then stop.

    So it never stops: every `check_s` it asks the SDK for each camera's state
    (a local lookup, no network) and calls open() again for any camera that is
    stopped or has given up. States the SDK is still working on -- preparing,
    recovering -- are left alone.

    Each reopen first closes the hold the previous open() took. The SDK counts
    holds, so reopening without that left one more behind after every robot
    reboot, and the stream could never be released again: the 2026-10-26 audit's
    finding 4.5. close_all() releases them when the bridge stops.
    """

    RETRY_STATES = ("stopped", "error")

    def __init__(self, adapter, cameras=CAMERAS, check_s: float = OPEN_RETRY_S, sleep=asyncio.sleep):
        self._adapter = adapter
        self._cameras = tuple(cameras)
        self._check_s = check_s
        self._sleep = sleep
        self.opened: dict[str, str] = {}
        self._failures: dict[str, int] = {}

    async def check_once(self) -> None:
        for camera in self._cameras:
            if camera in self.opened:
                try:
                    state = await self._adapter.video_state(camera)
                except Exception:
                    continue  # robot unreachable: nothing to reopen yet
                if state not in self.RETRY_STATES:
                    continue
                logger.warning("video: robot %s stream is %s -- reopening", camera, state)
                try:
                    await self._adapter.close_video(camera)
                except Exception as exc:  # reopening matters more than a clean release
                    logger.warning("video: could not release the old %s stream: %s", camera, exc)
                del self.opened[camera]
            try:
                self.opened[camera] = await self._adapter.open_video(camera)
                self._failures[camera] = 0
                logger.info("video: robot %s stream is up at %s", camera, self.opened[camera])
            except Exception as exc:
                count = self._failures[camera] = self._failures.get(camera, 0) + 1
                # First failure and then every ~5 minutes: a robot that is off
                # should not fill the journal.
                if count == 1 or count % 30 == 0:
                    logger.warning("video: could not open the robot's %s stream (%d tries): %s", camera, count, exc)

    async def run_forever(self) -> None:
        try:
            while True:
                await self.check_once()
                await self._sleep(self._check_s)
        finally:
            await self.close_all()

    async def close_all(self) -> None:
        """Releases every stream this keeper opened. The robot stops streaming
        only if nobody else is watching (see DobotAdapter.close_video)."""
        for camera in list(self.opened):
            try:
                await self._adapter.close_video(camera)
            except Exception as exc:
                logger.warning("video: could not release the %s stream: %s", camera, exc)
            self.opened.pop(camera, None)


Poster = Callable[[str, bytes, str, float], Tuple[int, bytes]]


def _http_post(url: str, body: bytes, content_type: str, timeout: float) -> Tuple[int, bytes]:
    request = urllib.request.Request(url, data=body, method="POST", headers={"Content-Type": content_type})
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            return response.status, response.read()
    except urllib.error.HTTPError as exc:
        return exc.code, exc.read()


# GO2RTC SELF-HEAL (2026-12-13). On rover-jetson that morning go2rtc started
# 5.6 s into boot -- before the clock was set (40 s) and long before the robot's
# cable link came up (~19 min) -- and its WebRTC module never registered
# /api/webrtc: every offer got Go's own "404 page not found" while the API,
# the RTSP pull and /api/frame.jpeg all worked, and port 8555 was held. The
# camera stayed dark until someone ran `systemctl restart roverhub-go2rtc`.
#
# That body is the fingerprint: go2rtc's own refusals (an unknown stream, a
# bad offer) say what is wrong; a route that does not exist says only this.
GO2RTC_ROUTE_MISSING = b"404 page not found"
GO2RTC_UNIT = "roverhub-go2rtc.service"
# The probe's period, and the least time between two restarts. systemd brings
# go2rtc back RestartSec (5 s) after it ends; give it time to come up before
# judging it again.
HEAL_PROBE_S = 60.0
HEAL_MIN_INTERVAL_S = 60.0
# After this many restarts in a row that did not bring the route back, wait
# HEAL_BACKOFF_S between tries instead (and say so loudly): something else is
# wrong, and restarting every minute would only hide it.
HEAL_MAX_QUICK = 3
HEAL_BACKOFF_S = 600.0


def go2rtc_route_missing(status: int, body: bytes) -> bool:
    """Whether go2rtc answered like a server with no /api/webrtc route."""
    return status == 404 and body.strip() == GO2RTC_ROUTE_MISSING


def _go2rtc_main_pid() -> Optional[int]:
    """The go2rtc unit's main PID from systemd (no root needed), or None."""
    out = subprocess.run(["systemctl", "show", "-p", "MainPID", "--value", GO2RTC_UNIT],
                         capture_output=True, text=True, timeout=5, check=False)
    try:
        pid = int(out.stdout.strip() or 0)
    except ValueError:
        return None
    return pid or None


def _end_process(pid: int) -> None:
    os.kill(pid, signal.SIGTERM)


class Go2rtcHealer:
    """Restarts go2rtc when its WebRTC route is missing (GO2RTC SELF-HEAL).

    Two ways in: the signal proxy reports every refused offer (`notice`), and
    a probe asks go2rtc every HEAL_PROBE_S whether the route exists -- so it is
    healed before anyone opens a camera, on a remote mission too.

    The restart ends go2rtc's main process (SIGTERM); the unit's
    Restart=always starts it again RestartSec later. The bridge and go2rtc run
    as the same user, so no sudo is needed. It never restarts more often than
    HEAL_MIN_INTERVAL_S, and after HEAL_MAX_QUICK restarts in a row that did
    not help it backs off to HEAL_BACKOFF_S and logs an error. Only the
    missing-route fingerprint triggers it: a robot whose stream is down, or a
    go2rtc that refuses an offer for a reason of its own, is not go2rtc's
    fault, and restarting it would change nothing.
    """

    def __init__(self, go2rtc_api_url: str, *, get: "Getter" = None, find_pid: Callable[[], Optional[int]] = _go2rtc_main_pid,
                 end: Callable[[int], None] = _end_process, clock: Callable[[], float] = time.monotonic,
                 probe_s: float = HEAL_PROBE_S):
        self._go2rtc = go2rtc_api_url.rstrip("/")
        self._get = get if get is not None else _http_get
        self._find_pid = find_pid
        self._end = end
        self._clock = clock
        self._probe_s = probe_s
        self._lock = threading.Lock()
        self._last_restart: Optional[float] = None
        self._quick = 0
        self.restarts = 0
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def notice(self, status: int, body: bytes) -> bool:
        """An answer go2rtc gave an offer. Restarts it (in the background) if
        the route is missing; True if a restart was started."""
        if not go2rtc_route_missing(status, body):
            return False
        return self._restart("an offer was refused with no /api/webrtc route")

    def probe(self) -> bool:
        """Ask go2rtc whether /api/webrtc exists, and heal it if not. A route
        that exists answers a bare GET with something else (it wants a POST);
        a go2rtc that does not answer at all is systemd's to restart."""
        try:
            status, body = self._get(f"{self._go2rtc}/api/webrtc", FRAME_TIMEOUT_S)
        except Exception:  # noqa: BLE001 -- not running: Restart=always covers that
            return False
        if go2rtc_route_missing(status, body):
            return self._restart("its /api/webrtc route is missing")
        with self._lock:
            if self._quick:
                logger.info("video: go2rtc's WebRTC route is back after %d restart(s)", self._quick)
            self._quick = 0
        return False

    def _restart(self, why: str) -> bool:
        with self._lock:
            now = self._clock()
            wait = HEAL_BACKOFF_S if self._quick >= HEAL_MAX_QUICK else HEAL_MIN_INTERVAL_S
            if self._last_restart is not None and now - self._last_restart < wait:
                return False
            self._last_restart = now
            self._quick += 1
            quick = self._quick
        try:
            pid = self._find_pid()
        except Exception as exc:  # noqa: BLE001
            logger.error("video: go2rtc needs a restart (%s) but its PID cannot be read (%s) -- run "
                         "`sudo systemctl restart %s`", why, exc, GO2RTC_UNIT)
            return False
        if pid is None:
            logger.error("video: go2rtc needs a restart (%s) but %s has no main process -- run "
                         "`sudo systemctl restart %s`", why, GO2RTC_UNIT, GO2RTC_UNIT)
            return False
        try:
            self._end(pid)
        except Exception as exc:  # noqa: BLE001 -- e.g. PermissionError: another user's process
            logger.error("video: go2rtc needs a restart (%s) but ending PID %d failed (%s) -- run "
                         "`sudo systemctl restart %s`", why, pid, exc, GO2RTC_UNIT)
            return False
        self.restarts += 1
        level = logging.ERROR if quick > HEAL_MAX_QUICK else logging.WARNING
        logger.log(level, "video: restarting go2rtc (PID %d): %s; systemd starts it again in a few seconds "
                   "(restart %d in a row%s)", pid, why, quick,
                   "; backing off, something else is wrong" if quick >= HEAL_MAX_QUICK else "")
        return True

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop.clear()

        def loop() -> None:
            # First look soon after start: the bridge and go2rtc start together
            # at boot, which is exactly when the route goes missing.
            if self._stop.wait(min(15.0, self._probe_s)):
                return
            while True:
                try:
                    self.probe()
                except Exception:  # noqa: BLE001 -- the probe must outlive anything
                    logger.exception("video: go2rtc probe failed")
                if self._stop.wait(self._probe_s):
                    return

        self._thread = threading.Thread(target=loop, name="go2rtc-healer", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2)
            self._thread = None


class WebRtcSignalProxy:
    """`POST /video/{camera}/webrtc`: browser SDP offer in, go2rtc's answer out.

    The body is sent as text/plain by the browser so the request stays a CORS
    "simple request" and needs no preflight; OPTIONS is answered anyway in case
    a client sends application/sdp.

    `stabilised` names the cameras whose offers go to `<camera>_steady`
    (BridgeConfig.video_stabilise). `?raw=1` asks for the unstabilised stream
    -- the browser sends it when its viewer has turned Steady off or is
    driving, where the lookahead's delay matters -- and is accepted and ignored
    for a camera that is not stabilised. Only known camera names ever reach
    go2rtc, whatever the list says.
    """

    def __init__(self, go2rtc_api_url: str, host: str = "0.0.0.0", port: int = 8090, post: Poster = _http_post,
                 stabilised: Iterable[str] = (), healer: Optional["Go2rtcHealer"] = None):
        self._go2rtc = go2rtc_api_url.rstrip("/")
        self._healer = healer
        self._stabilised = frozenset(c for c in stabilised if c in GO2RTC_STREAMS)
        self._host = host
        self._port = port
        self._post = post
        self._server: Optional[ThreadingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None

    @property
    def port(self) -> int:
        if self._server is not None:
            return self._server.server_address[1]
        return self._port

    def stream_for(self, camera: str, raw: bool = False) -> Optional[str]:
        """The go2rtc stream an offer for `camera` goes to; None if unknown."""
        stream = GO2RTC_STREAMS.get(camera)
        if stream is not None and camera in self._stabilised and not raw:
            stream += STEADY_SUFFIX
        return stream

    def answer(self, camera: str, offer: bytes, raw: bool = False) -> Tuple[int, bytes]:
        """(status, body) for an offer. Separate from the HTTP handler so it can
        be tested without a socket. raw=True: the unstabilised stream."""
        stream = self.stream_for(camera, raw)
        if stream is None:
            return 404, b"unknown camera"
        if not offer or len(offer) > MAX_OFFER_BYTES or not offer.lstrip().startswith(b"v=0"):
            return 400, b"expected an SDP offer"
        try:
            status, body = self._post(
                f"{self._go2rtc}/api/webrtc?src={stream}", offer, "application/sdp", SIGNAL_TIMEOUT_S,
            )
        except Exception as exc:
            # go2rtc not installed or not running -- the browser falls back to MJPEG.
            logger.warning("video: go2rtc did not answer the %s WebRTC offer: %s", stream, exc)
            return 502, b"go2rtc unreachable"
        if status not in (200, 201):
            logger.warning("video: go2rtc refused the %s WebRTC offer (%s): %s", stream, status, body[:200])
            if self._healer is not None and self._healer.notice(status, body):
                # The browser tries again on its own; go2rtc is back in seconds.
                return 503, b"go2rtc is restarting"
            return 502, b"go2rtc refused the offer"
        return 200, body

    def start(self) -> None:
        if self._server is not None:
            return
        proxy = self

        class _Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args) -> None:
                pass

            def _cors(self) -> None:
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Access-Control-Allow-Methods", "POST, OPTIONS")
                self.send_header("Access-Control-Allow-Headers", "Content-Type")

            def _camera(self) -> Optional[str]:
                parts = self.path.split("?", 1)[0].strip("/").split("/")
                if len(parts) == 3 and parts[0] == "video" and parts[2] == "webrtc":
                    return parts[1]
                return None

            def _raw(self) -> bool:
                values = parse_qs(urlsplit(self.path).query).get("raw", [])
                return bool(values) and values[-1].strip().lower() in ("1", "true", "yes")

            def do_OPTIONS(self) -> None:
                self.send_response(204 if self._camera() else 404)
                self._cors()
                self.end_headers()

            def do_POST(self) -> None:
                camera = self._camera()
                length = int(self.headers.get("Content-Length") or 0)
                if length > MAX_OFFER_BYTES:
                    status, body = 413, b"offer too large"
                else:
                    # Read the body even when refusing: closing a socket with
                    # unread data can send a TCP reset instead of the response.
                    offer = self.rfile.read(length)
                    status, body = (404, b"") if camera is None else proxy.answer(camera, offer, raw=self._raw())
                self.send_response(status)
                self._cors()
                self.send_header("Content-Type", "application/sdp" if status == 200 else "text/plain")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        self._server = ThreadingHTTPServer((self._host, self._port), _Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()
        logger.info("video_relay forwarding WebRTC offers on http://%s:%s/video/{camera}/webrtc (stabilised: %s)",
                    self._host, self.port, ", ".join(sorted(self._stabilised)) or "none")

    def stop(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        if self._thread is not None:
            self._thread.join(timeout=2)
            self._thread = None


Getter = Callable[[str, float], Tuple[int, bytes]]


def _http_get(url: str, timeout: float) -> Tuple[int, bytes]:
    try:
        with urllib.request.urlopen(url, timeout=timeout) as response:
            return response.status, response.read()
    except urllib.error.HTTPError as exc:
        return exc.code, exc.read()


class Go2rtcFrameSource:
    """SNAPSHOT's frame source in RTSP mode: one JPEG decoded by go2rtc on demand.

    Same interface as StreamManager.latest_frame_with_time, so capture_snapshot
    needs no change. Raises SnapshotError naming the likely cause rather than
    returning nothing, because capture_snapshot's own "no frame" message talks
    about DDS, which is not involved here.
    """

    def __init__(self, go2rtc_api_url: str, get: Getter = _http_get, clock=lambda: utc_now()):
        self._go2rtc = go2rtc_api_url.rstrip("/")
        self._get = get
        self._clock = clock

    def latest_frame_with_time(self, camera: str) -> Tuple[Optional[bytes], Optional[datetime]]:
        stream = GO2RTC_STREAMS.get(camera)
        if stream is None:
            return None, None
        try:
            status, body = self._get(f"{self._go2rtc}/api/frame.jpeg?src={stream}", FRAME_TIMEOUT_S)
        except Exception as exc:
            raise SnapshotError(f"go2rtc is not answering on {self._go2rtc} ({exc}) -- is roverhub-go2rtc running?") from exc
        if status != 200 or not body.startswith(b"\xff\xd8"):
            raise SnapshotError(
                f"go2rtc returned no {camera} frame (HTTP {status}) -- check the robot's stream "
                "is up and that ffmpeg is installed on this device"
            )
        return body, self._clock()
