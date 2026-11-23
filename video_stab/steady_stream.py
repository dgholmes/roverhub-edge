#!/usr/bin/env python3
"""A stabilised copy of one robot camera, for go2rtc's `<camera>_steady` stream.

go2rtc runs this as an exec: source (deploy/go2rtc.yaml) only while someone
watches the steady stream, and the bridge routes a browser there only when
VIDEO_STABILISE names the camera -- so it costs nothing while switched off:

    go2rtc front (loopback RTSP) --ffmpeg decode--> rawvideo bgr24 on a pipe
        --> StreamStabiliser (stabiliser.py) --> rawvideo on a pipe
        --ffmpeg libx264 ultrafast--> RTSP publish back into go2rtc ({output})

    python3 steady_stream.py --src rtsp://127.0.0.1:8554/front --output rtsp://127.0.0.1:8554/<path>

The Orin Nano has NO hardware video encoder, so the re-encode is on the CPU: a
720p15 stream measured ~24 ms/frame to stabilise plus ~17 % of a core for x264
ultrafast -- about half a core all told (root repo, tools/video_stab/README.md).
That is why it is off by default. Every --log-every frames this prints the
measured cost to stderr; go2rtc logs its exec children's stderr only when its
`exec` log module is at debug (deploy/go2rtc.yaml sets that).

Must run under the Jetson's system python3 (3.10) with apt's OpenCV 4.5.4 and
numpy, and nothing else.
"""
from __future__ import annotations

import argparse
import signal
import subprocess
import sys
import time
from typing import Callable, List, Optional, Sequence

import numpy as np

from stabiliser import StreamStabiliser

LOG_EVERY = 150   # 10 s at 15 fps


# --------------------------------------------------------------------------
# ffmpeg on either side
# --------------------------------------------------------------------------

def decoder_command(src: str, width: int, height: int, ffmpeg: str = "ffmpeg") -> List[str]:
    """RTSP in, raw BGR frames of a FIXED size out on stdout: the scale keeps
    the stabiliser and the encoder on one size whatever the source does."""
    return [
        ffmpeg, "-hide_banner", "-loglevel", "error", "-nostdin",
        "-rtsp_transport", "tcp", "-fflags", "nobuffer", "-flags", "low_delay",
        "-i", src,
        "-an", "-vf", "scale={}:{}".format(width, height),
        "-pix_fmt", "bgr24", "-f", "rawvideo", "-",
    ]


def encoder_command(output: str, width: int, height: int, fps: float, ffmpeg: str = "ffmpeg") -> List[str]:
    """Raw BGR frames in on stdin, low-latency H.264 published over RTSP. No
    B-frames and a keyframe every second, so a viewer joining late starts fast."""
    gop = max(1, int(round(fps)))
    return [
        ffmpeg, "-hide_banner", "-loglevel", "error",
        "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", "{}x{}".format(width, height),
        "-r", "{:g}".format(fps), "-i", "-",
        "-an", "-c:v", "libx264", "-preset", "ultrafast", "-tune", "zerolatency",
        "-bf", "0", "-g", str(gop), "-pix_fmt", "yuv420p",
        "-f", "rtsp", "-rtsp_transport", "tcp", output,
    ]


def _die_with_parent() -> None:
    """Child-side, before exec: ask Linux to SIGTERM this ffmpeg if we die.
    go2rtc stops an exec source with SIGKILL unless told otherwise, and a
    SIGKILLed python cannot stop its children -- an orphaned decoder would keep
    pulling the camera from go2rtc for nobody."""
    try:
        import ctypes
        libc = ctypes.CDLL("libc.so.6", use_errno=True)
        libc.prctl(1, int(signal.SIGTERM))   # PR_SET_PDEATHSIG
    except Exception:
        pass


def _popen_kwargs() -> dict:
    return {"preexec_fn": _die_with_parent} if sys.platform.startswith("linux") else {}


def _stop_process(proc) -> None:
    if proc is None or proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()


class FfmpegReader:
    """Whole frames from an ffmpeg decoder; None once it ends."""

    def __init__(self, src: str, width: int, height: int, ffmpeg: str = "ffmpeg", popen=subprocess.Popen):
        self.width, self.height = width, height
        self.frame_bytes = width * height * 3
        self._proc = popen(decoder_command(src, width, height, ffmpeg),
                           stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, **_popen_kwargs())
        self._closed = False

    def read(self) -> Optional[np.ndarray]:
        buf = self._proc.stdout.read(self.frame_bytes)
        if not buf or len(buf) < self.frame_bytes:
            return None
        return np.frombuffer(buf, dtype=np.uint8).reshape(self.height, self.width, 3)

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        _stop_process(self._proc)


class FfmpegWriter:
    """Frames into an ffmpeg encoder that publishes them over RTSP."""

    def __init__(self, output: str, width: int, height: int, fps: float, ffmpeg: str = "ffmpeg",
                 popen=subprocess.Popen):
        self._proc = popen(encoder_command(output, width, height, fps, ffmpeg),
                           stdin=subprocess.PIPE, **_popen_kwargs())
        self._closed = False

    def write(self, frame: np.ndarray) -> None:
        self._proc.stdin.write(np.ascontiguousarray(frame).tobytes())

    def close(self) -> None:
        """Close the encoder's input so it finishes; stop it if it will not."""
        if self._closed:
            return
        self._closed = True
        try:
            self._proc.stdin.close()
        except (BrokenPipeError, OSError):
            pass
        try:
            self._proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            _stop_process(self._proc)


# --------------------------------------------------------------------------
# the loop
# --------------------------------------------------------------------------

def _stderr(message: str) -> None:
    sys.stderr.write(message + "\n")
    sys.stderr.flush()


def run(reader, writer, stabiliser: StreamStabiliser, should_stop: Callable[[], bool] = lambda: False,
        log: Callable[[str], None] = _stderr, log_every: int = LOG_EVERY,
        clock: Callable[[], float] = time.perf_counter, name: str = "") -> int:
    """Read, stabilise, write until the source ends or a stop is asked for;
    then flush the frames still in the lookahead. 0 on a clean end, 1 when the
    output went away (go2rtc stopped listening)."""
    label = "steady_stream {}:".format(name) if name else "steady_stream:"
    budget_ms = 1000.0 / stabiliser.fps
    stab_ms: List[float] = []
    write_ms: List[float] = []
    status = 0

    def write_all(frames) -> None:
        t0 = clock()
        for out in frames:
            writer.write(out.frame)
        write_ms.append((clock() - t0) * 1000.0)

    try:
        while not should_stop():
            frame = reader.read()
            if frame is None:
                break
            t0 = clock()
            ready = stabiliser.push(frame)
            stab_ms.append((clock() - t0) * 1000.0)
            write_all(ready)
            if log_every and stabiliser.frames_in % log_every == 0:
                log("{} {} frames, stabilise {:.1f} ms/frame (max {:.1f}), write {:.1f} ms, "
                    "budget {:.1f} ms; {} clamped, {} resets, {} ms delay".format(
                        label, stabiliser.frames_in, sum(stab_ms) / len(stab_ms), max(stab_ms),
                        sum(write_ms) / max(1, len(write_ms)), budget_ms,
                        stabiliser.clamped, stabiliser.resets,
                        int(round(stabiliser.delay_frames * budget_ms))))
                stab_ms.clear()
                write_ms.clear()
        write_all(stabiliser.flush())
    except (BrokenPipeError, OSError) as exc:
        log("{} output closed ({}) -- stopping".format(label, exc))
        status = 1
    finally:
        reader.close()
        writer.close()
    log("{} stopped after {} frames in, {} out".format(label, stabiliser.frames_in, stabiliser.frames_out))
    return status


class Stopper:
    """SIGTERM/SIGINT: stop at the next frame, and end a read that is blocked
    on a stalled source by stopping the decoder (its pipe then reads EOF)."""

    def __init__(self, reader):
        self._reader = reader
        self.requested = False

    def request(self, *_args) -> None:
        self.requested = True
        try:
            self._reader.close()
        except Exception:
            pass

    def __call__(self) -> bool:
        return self.requested


def _install_stop_handlers(stop: Stopper) -> None:
    signal.signal(signal.SIGTERM, stop.request)
    signal.signal(signal.SIGINT, stop.request)


# --------------------------------------------------------------------------

def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Stabilise one camera stream for go2rtc.")
    p.add_argument("--src", required=True, help="RTSP source, e.g. rtsp://127.0.0.1:8554/front")
    p.add_argument("--output", required=True, help="RTSP URL to publish to (go2rtc's {output})")
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--fps", type=float, default=15.0)
    p.add_argument("--lookahead", type=int, default=4,
                   help="frames of added delay for the Gaussian smoother; 0 = causal (default 4 = 267 ms)")
    p.add_argument("--cutoff-hz", type=float, default=0.6,
                   help="motion slower than this is kept as deliberate (default 0.6)")
    p.add_argument("--crop", type=float, default=0.08, help="share of width/height cropped (default 0.08)")
    p.add_argument("--est-width", type=int, default=480, help="width motion is estimated at (default 480)")
    p.add_argument("--log-every", type=int, default=LOG_EVERY, help="frames between cost lines on stderr")
    p.add_argument("--ffmpeg", default="ffmpeg")
    args = p.parse_args(argv)
    if args.width <= 0 or args.height <= 0 or args.width % 2 or args.height % 2:
        p.error("--width and --height must be positive and even (yuv420p)")
    return args


def main(argv: Optional[Sequence[str]] = None, make_reader=None, make_writer=None) -> int:
    args = parse_args(argv)
    try:
        stabiliser = StreamStabiliser(fps=args.fps, cutoff_hz=args.cutoff_hz, lookahead=args.lookahead,
                                      crop=args.crop, est_width=args.est_width)
    except ValueError as exc:
        _stderr("steady_stream: {}".format(exc))
        raise SystemExit(2) from exc
    if make_reader is None:
        def make_reader(src, w, h):
            return FfmpegReader(src, w, h, ffmpeg=args.ffmpeg)
    if make_writer is None:
        def make_writer(out, w, h, fps):
            return FfmpegWriter(out, w, h, fps, ffmpeg=args.ffmpeg)

    name = args.src.rstrip("/").rsplit("/", 1)[-1]
    reader = make_reader(args.src, args.width, args.height)
    stop = Stopper(reader)
    _install_stop_handlers(stop)
    try:
        writer = make_writer(args.output, args.width, args.height, args.fps)
    except Exception:
        reader.close()
        raise
    _stderr("steady_stream {}: {}x{} @ {:g} fps, lookahead {} ({} ms), cutoff {:g} Hz, crop {:.0%}".format(
        name, args.width, args.height, args.fps, args.lookahead,
        int(round(args.lookahead * 1000.0 / args.fps)), args.cutoff_hz, args.crop))
    return run(reader, writer, stabiliser, should_stop=stop, log_every=args.log_every, name=name)


if __name__ == "__main__":
    sys.exit(main())
