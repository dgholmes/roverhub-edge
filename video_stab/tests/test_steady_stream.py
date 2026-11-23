"""steady_stream.py, the process go2rtc runs for <camera>_steady: with fake
readers and writers, so no ffmpeg and no network."""
import io

import numpy as np
import pytest

import steady_stream
from steady_stream import (
    FfmpegReader,
    FfmpegWriter,
    decoder_command,
    encoder_command,
    parse_args,
    run,
)
from stabiliser import StreamStabiliser
from conftest import shaken_frame

SMALL_W, SMALL_H = 160, 90


class FakeReader:
    def __init__(self, frames):
        self.frames = list(frames)
        self.closed = 0

    def read(self):
        return self.frames.pop(0) if self.frames else None

    def close(self):
        self.closed += 1


class FakeWriter:
    def __init__(self, fail_after=None):
        self.frames = []
        self.closed = 0
        self.fail_after = fail_after

    def write(self, frame):
        if self.fail_after is not None and len(self.frames) >= self.fail_after:
            raise BrokenPipeError("go2rtc went away")
        self.frames.append(frame)

    def close(self):
        self.closed += 1


@pytest.fixture
def frames(base_image):
    return [shaken_frame(base_image, 3.0 * (i % 3), -2.0 * (i % 2), 0.0, SMALL_W, SMALL_H)
            for i in range(20)]


def _stab(lookahead=4):
    return StreamStabiliser(fps=15.0, lookahead=lookahead, est_width=SMALL_W)


# --- the loop -------------------------------------------------------------------


@pytest.mark.parametrize("lookahead", [0, 4])
def test_run_passes_every_frame_through_and_stops_on_eof(frames, lookahead):
    reader, writer, logs = FakeReader(frames), FakeWriter(), []
    assert run(reader, writer, _stab(lookahead), log=logs.append) == 0
    assert len(writer.frames) == len(frames)
    assert all(f.shape == (SMALL_H, SMALL_W, 3) for f in writer.frames)
    assert reader.closed >= 1 and writer.closed >= 1


def test_run_stops_when_asked_and_still_flushes(frames):
    reader, writer = FakeReader(frames), FakeWriter()
    calls = {"n": 0}

    def should_stop():
        calls["n"] += 1
        return calls["n"] > 8

    assert run(reader, writer, _stab(4), should_stop=should_stop, log=lambda m: None) == 0
    # 8 frames read; the 4 still in the lookahead are flushed, none lost.
    assert len(writer.frames) == 8
    assert len(reader.frames) == len(frames) - 8


def test_run_exits_nonzero_when_the_output_goes_away(frames):
    reader, writer, logs = FakeReader(frames), FakeWriter(fail_after=3), []
    assert run(reader, writer, _stab(0), log=logs.append) == 1
    assert len(writer.frames) == 3
    assert reader.closed >= 1 and writer.closed >= 1
    assert any("output" in m for m in logs)


def test_run_logs_per_frame_cost_every_n_frames(frames):
    logs = []
    ticks = iter(range(0, 10_000, 5))      # every clock read is 5 ms later
    run(FakeReader(frames), FakeWriter(), _stab(4), log=logs.append, log_every=10,
        clock=lambda: next(ticks) / 1000.0, name="front")
    timing = [m for m in logs if "ms/frame" in m]
    assert len(timing) == 2                 # after frames 10 and 20
    assert timing[0].startswith("steady_stream front:")
    assert "budget 66.7 ms" in timing[0]


# --- ffmpeg on either side ------------------------------------------------------


def test_decoder_reads_rawvideo_bgr24_over_tcp_at_a_fixed_size():
    cmd = decoder_command("rtsp://127.0.0.1:8554/front", 1280, 720)
    assert cmd[0] == "ffmpeg"
    assert cmd[cmd.index("-rtsp_transport") + 1] == "tcp"
    assert cmd[cmd.index("-i") + 1] == "rtsp://127.0.0.1:8554/front"
    assert cmd[cmd.index("-vf") + 1] == "scale=1280:720"
    assert cmd[cmd.index("-pix_fmt") + 1] == "bgr24"
    assert cmd[cmd.index("-f") + 1] == "rawvideo"
    assert cmd[-1] == "-"
    assert "-an" in cmd


def test_encoder_is_low_latency_x264_published_over_rtsp():
    cmd = encoder_command("rtsp://127.0.0.1:8554/abc", 1280, 720, 15.0)
    joined = " ".join(cmd)
    assert "-f rawvideo -pix_fmt bgr24 -s 1280x720" in joined
    assert ("-c:v libx264 -preset ultrafast -tune zerolatency -bf 0 -g 15 -pix_fmt yuv420p "
            "-f rtsp -rtsp_transport tcp rtsp://127.0.0.1:8554/abc") in joined
    assert cmd[cmd.index("-i") + 1] == "-"


class _FakeProc:
    def __init__(self, stdout=None, stdin=None):
        self.stdout = stdout
        self.stdin = stdin
        self.terminated = 0
        self.returncode = None

    def poll(self):
        return self.returncode

    def terminate(self):
        self.terminated += 1
        self.returncode = -15

    def kill(self):
        self.returncode = -9

    def wait(self, timeout=None):
        return self.returncode


def test_reader_returns_whole_frames_then_none_on_a_short_read():
    w, h = 4, 2
    one = bytes(range(w * h * 3))
    proc = _FakeProc(stdout=io.BytesIO(one + one + one[:5]))
    seen = []
    reader = FfmpegReader("rtsp://x/front", w, h, popen=lambda cmd, **kw: seen.append(cmd) or proc)
    a, b, c = reader.read(), reader.read(), reader.read()
    assert a.shape == (h, w, 3) and a.dtype == np.uint8
    assert a.tobytes() == one and b.tobytes() == one
    assert c is None
    reader.close()
    reader.close()
    assert proc.terminated == 1
    assert seen and seen[0][-1] == "-"


def test_writer_sends_raw_bytes_and_closes_its_input():
    sink = io.BytesIO()
    sink.close = lambda: setattr(sink, "was_closed", True)
    proc = _FakeProc(stdin=sink)
    writer = FfmpegWriter("rtsp://x/out", 4, 2, 15.0, popen=lambda cmd, **kw: proc)
    writer.write(np.full((2, 4, 3), 7, np.uint8))
    assert sink.getvalue() == bytes([7]) * 24
    writer.close()
    assert getattr(sink, "was_closed", False)


# --- the command line -----------------------------------------------------------


def test_cli_defaults_are_the_consoles_auto_steady_settings():
    args = parse_args(["--src", "rtsp://127.0.0.1:8554/front", "--output", "rtsp://127.0.0.1:8554/x"])
    assert (args.width, args.height, args.fps) == (1280, 720, 15.0)
    assert (args.lookahead, args.cutoff_hz, args.crop) == (4, 0.6, 0.08)


def test_main_wires_reader_stabiliser_and_writer(frames, monkeypatch):
    made = {}

    def make_reader(src, w, h):
        made["reader"] = (src, w, h)
        return FakeReader(frames)

    def make_writer(out, w, h, fps):
        made["writer"] = FakeWriter()
        made["writer_args"] = (out, w, h, fps)
        return made["writer"]

    monkeypatch.setattr(steady_stream, "_install_stop_handlers", lambda stop: None)
    code = steady_stream.main(
        ["--src", "rtsp://127.0.0.1:8554/front", "--output", "rtsp://127.0.0.1:8554/x",
         "--width", str(SMALL_W), "--height", str(SMALL_H), "--lookahead", "2"],
        make_reader=make_reader, make_writer=make_writer,
    )
    assert code == 0
    assert made["reader"] == ("rtsp://127.0.0.1:8554/front", SMALL_W, SMALL_H)
    assert made["writer_args"] == ("rtsp://127.0.0.1:8554/x", SMALL_W, SMALL_H, 15.0)
    assert len(made["writer"].frames) == len(frames)


def test_stop_request_ends_a_blocked_read():
    reader = FakeReader([])
    stop = steady_stream.Stopper(reader)
    assert not stop()
    stop.request()
    assert stop() and reader.closed == 1


def test_main_refuses_bad_settings():
    with pytest.raises(SystemExit):
        steady_stream.main(["--src", "a", "--output", "b", "--crop", "0.7"])
