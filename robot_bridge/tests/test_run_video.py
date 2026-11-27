"""RunVideoRecorder copies go2rtc's fMP4 stream to a file without touching it,
records when the first byte came, and never raises (spec 2026-11-27 section 2)."""
import threading
import time
from pathlib import Path

import run_video
from run_video import RunVideoRecorder, remux_faststart


class FakeStream:
    """A blocking HTTP body: hands out `chunks`, then blocks until closed
    (a live stream never ends by itself) unless `end` is set."""

    def __init__(self, chunks, end=False, fail_after=None):
        self._chunks = list(chunks)
        self._end = end
        self._fail_after = fail_after
        self._closed = threading.Event()
        self.reads = 0

    def read(self, n):
        self.reads += 1
        if self._fail_after is not None and self.reads > self._fail_after:
            raise OSError("connection reset")
        if self._chunks:
            return self._chunks.pop(0)
        if self._end:
            return b""
        self._closed.wait(10)
        return b""

    def close(self):
        self._closed.set()


def wait_for(cond, timeout=3.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if cond():
            return True
        time.sleep(0.01)
    return False


def no_remux(path, ffmpeg):
    return None


def test_copies_the_stream_bytes_and_records_the_first_byte(tmp_path):
    urls = []
    stream = FakeStream([b"ftyp....", b"moof", b"mdat"])

    def opener(url, timeout):
        urls.append(url)
        return stream

    rec = RunVideoRecorder("http://127.0.0.1:1984/", ["front"], None, opener=opener, remux=no_remux)
    rec.start(tmp_path, "run-1")
    assert wait_for(lambda: rec.started_at().get("front"))
    assert wait_for(lambda: stream.reads >= 4)
    t0 = time.monotonic()
    result = rec.stop()
    assert time.monotonic() - t0 < 2.0           # the blocked read was closed promptly
    assert urls == ["http://127.0.0.1:1984/api/stream.mp4?src=front"]
    assert (tmp_path / "video" / "run_front.mp4").read_bytes() == b"ftyp....moofmdat"
    assert result["front"]["started_at"].endswith("Z")
    assert result["front"]["note"] is None


def test_without_ffmpeg_the_file_is_kept_as_recorded(tmp_path):
    rec = RunVideoRecorder("http://x", ["front"], None, opener=lambda u, t: FakeStream([b"abc"]))
    rec.start(tmp_path, "r")
    assert wait_for(lambda: rec.started_at())
    result = rec.stop()
    assert (tmp_path / "video" / "run_front.mp4").read_bytes() == b"abc"
    assert result["front"]["note"] is None


def test_remux_runs_ffmpeg_copy_faststart_and_replaces_the_file(tmp_path):
    src = tmp_path / "run_front.mp4"
    src.write_bytes(b"fragmented")
    seen = []

    class Done:
        returncode = 0
        stderr = b""

    def fake_run(cmd, capture_output, timeout):
        seen.append(cmd)
        Path(cmd[-1]).write_bytes(b"faststarted")
        return Done()

    assert remux_faststart(src, "/usr/bin/ffmpeg", run=fake_run) is None
    cmd = seen[0]
    i = cmd.index("/usr/bin/ffmpeg")
    assert cmd[i:i + 6] == ["/usr/bin/ffmpeg", "-y", "-loglevel", "error", "-i", str(src)]
    assert ["-c", "copy"] == cmd[i + 6:i + 8]
    assert "+faststart" in cmd
    assert src.read_bytes() == b"faststarted"


def test_a_failed_remux_keeps_the_original_and_says_why(tmp_path):
    src = tmp_path / "run_front.mp4"
    src.write_bytes(b"fragmented")

    class Failed:
        returncode = 1
        stderr = b"moov atom not found\n"

    note = remux_faststart(src, "ffmpeg", run=lambda cmd, capture_output, timeout: Failed())
    assert "moov atom not found" in note
    assert src.read_bytes() == b"fragmented"


def test_go2rtc_down_becomes_a_note_not_an_exception(tmp_path):
    def opener(url, timeout):
        raise ConnectionRefusedError("refused")

    rec = RunVideoRecorder("http://x", ["front"], None, opener=opener, remux=no_remux)
    rec.start(tmp_path, "r")
    result = rec.stop()
    assert result["front"]["started_at"] is None
    assert "refused" in result["front"]["note"]
    assert not (tmp_path / "video" / "run_front.mp4").exists()


def test_a_stream_error_mid_run_is_a_note_and_keeps_what_was_copied(tmp_path):
    rec = RunVideoRecorder("http://x", ["front"], None,
                           opener=lambda u, t: FakeStream([b"aa", b"bb"], fail_after=2), remux=no_remux)
    rec.start(tmp_path, "r")
    assert wait_for(lambda: not rec._copies["front"].thread.is_alive())
    result = rec.stop()
    assert "connection reset" in result["front"]["note"]
    assert result["front"]["started_at"] is not None
    assert (tmp_path / "video" / "run_front.mp4").read_bytes() == b"aabb"


def test_a_camera_that_sends_nothing_leaves_no_file_and_a_note(tmp_path):
    rec = RunVideoRecorder("http://x", ["front"], None, opener=lambda u, t: FakeStream([]), remux=no_remux)
    rec.start(tmp_path, "r")
    time.sleep(0.05)
    result = rec.stop()
    assert result["front"]["started_at"] is None
    assert "no video arrived" in result["front"]["note"]
    assert not (tmp_path / "video" / "run_front.mp4").exists()


def test_the_size_limit_ends_the_copy(tmp_path):
    rec = RunVideoRecorder("http://x", ["front"], None,
                           opener=lambda u, t: FakeStream([b"x" * 10] * 5), remux=no_remux, max_bytes=25)
    rec.start(tmp_path, "r")
    assert wait_for(lambda: not rec._copies["front"].thread.is_alive())
    result = rec.stop()
    assert "limit" in result["front"]["note"]
    assert (tmp_path / "video" / "run_front.mp4").stat().st_size == 30


def test_unknown_cameras_are_ignored(tmp_path):
    rec = RunVideoRecorder("http://x", ["front", "roof"], None, opener=lambda u, t: FakeStream([]))
    assert rec.cameras == ("front",)


def test_read_timeouts_keep_waiting_until_stop(tmp_path, monkeypatch):
    class Stalled:
        def __init__(self):
            self.n = 0

        def read(self, n):
            self.n += 1
            if self.n == 1:
                return b"hdr"
            time.sleep(0.01)
            raise TimeoutError()

        def close(self):
            pass

    stream = Stalled()
    rec = RunVideoRecorder("http://x", ["front"], None, opener=lambda u, t: stream, remux=no_remux)
    rec.start(tmp_path, "r")
    assert wait_for(lambda: stream.n > 5)
    assert rec._copies["front"].thread.is_alive()
    result = rec.stop()
    assert result["front"]["note"] is None
    assert run_video.video_name("front") == "run_front.mp4"
