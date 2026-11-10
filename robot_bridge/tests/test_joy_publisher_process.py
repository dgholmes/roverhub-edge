"""The /joy child process: only its pure parts run here.

The DDS half needs cyclonedds, which exists only on the edge devices, so what is
pinned is the line protocol -- above all that an unsafe frame is refused and
that importing the module never pulls cyclonedds into the bridge.
"""
import json
import threading
import time

from joy_mapping import JOY_HZ, REST_FRAME, is_safe_frame, joy_frame
from joy_publisher_process import (
    REST_ON_EOF_FRAMES,
    LatestFrame,
    feed_loop,
    parse_frame_line,
    publish_loop,
    publish_until_eof,
    watch_loop,
)

WAIT_S = 5.0  # generous upper bound on thread hand-offs; never reached when passing


def test_a_valid_frame_line_parses():
    axes, buttons = joy_frame(0.3, 0.5, 0.0)
    assert parse_frame_line(json.dumps({"axes": axes, "buttons": buttons})) == (axes, buttons)


def test_an_unsafe_frame_is_refused_not_published():
    axes, buttons = joy_frame(0.3, 0.5, 0.0)
    buttons[1] = 1
    assert isinstance(parse_frame_line(json.dumps({"axes": axes, "buttons": buttons})), str)


def test_a_frame_with_a_stray_axis_is_refused():
    axes, buttons = joy_frame(0.0, 0.0, 0.0)
    axes[4] = 0.5
    assert isinstance(parse_frame_line(json.dumps({"axes": axes, "buttons": buttons})), str)


def test_garbage_is_refused():
    assert isinstance(parse_frame_line("not json"), str)
    assert isinstance(parse_frame_line(json.dumps({"axes": [0.0]})), str)
    assert isinstance(parse_frame_line(json.dumps([1, 2])), str)
    assert isinstance(parse_frame_line(json.dumps({"axes": "x", "buttons": "y"})), str)
    assert isinstance(parse_frame_line(json.dumps({"axes": [None] * 8, "buttons": [0] * 11})), str)


def test_importing_the_module_does_not_import_cyclonedds():
    import importlib
    import sys

    importlib.import_module("joy_publisher_process")
    assert "cyclonedds" not in sys.modules


def test_a_watcher_failure_is_reported_not_swallowed():
    failures = []

    def take():
        raise RuntimeError("reader gone")

    watch_loop(take, lambda: 1, lambda _m: None, failures.append, sleep=lambda _s: None)
    assert len(failures) == 1 and isinstance(failures[0], RuntimeError)


def test_the_watcher_reports_readers_and_foreign_samples():
    out, ticks = [], iter([False, True, True])

    def take():
        try:
            return next(ticks)
        except StopIteration:
            raise RuntimeError("end")

    watch_loop(take, lambda: 1, out.append, lambda _e: None, sleep=lambda _s: None, clock=lambda: 10.0)
    assert out == [{"readers": 1}, {"foreign": True}]


def _line(frame):
    axes, buttons = frame
    return json.dumps({"axes": axes, "buttons": buttons}) + "\n"


def test_a_slow_publish_skips_to_the_newest_frame():
    """Latest wins: frames that arrive during a slow write are never queued.

    A Reliable write can block up to 100 ms; a FIFO would then deliver seconds
    of stale drive sticks before the bridge's rest frames.
    """
    slot = LatestFrame()
    published = []
    first_started, release, two_done = threading.Event(), threading.Event(), threading.Event()

    def slow_publish(frame):
        published.append(frame)
        if len(published) == 1:
            first_started.set()
            assert release.wait(WAIT_S)
        if len(published) == 2:
            two_done.set()

    worker = threading.Thread(target=publish_loop, args=(slot, slow_publish))
    worker.start()
    first = joy_frame(0.0, 0.3, 0.0)
    slot.put(first)
    assert first_started.wait(WAIT_S)

    for i in range(50):
        slot.put(joy_frame(0.0, 0.3 + i / 100, 0.0))
    rest = (list(REST_FRAME[0]), list(REST_FRAME[1]))
    slot.put(rest)
    release.set()
    assert two_done.wait(WAIT_S)
    slot.close()
    worker.join(WAIT_S)

    assert not worker.is_alive()
    assert published == [first, rest]


def test_close_drops_a_pending_frame_and_ends_the_loop():
    slot = LatestFrame()
    slot.put(joy_frame(0.0, 0.5, 0.0))
    slot.close()
    published = []
    publish_loop(slot, published.append)
    assert published == []


def test_feed_loop_parses_rejects_and_closes_on_eof():
    slot = LatestFrame()
    emitted = []
    good = joy_frame(0.3, 0.0, 0.0)
    bad_axes, bad_buttons = joy_frame(0.0, 0.0, 0.0)
    bad_buttons[1] = 1
    lines = ["\n", "garbage\n", _line(good), _line((bad_axes, bad_buttons))]
    feed_loop(iter(lines), slot, emitted.append)

    assert emitted == [{"rejected": "not json"}, {"rejected": "unsafe frame"}]
    published = []
    publish_loop(slot, published.append)  # returns at once: EOF closed the slot
    assert published == []


# --- a killed parent: EOF must leave the robot resting, not holding a stick ---


def _eof_run(driving_frames):
    """Feed driving frames then EOF through the real loops; return (published, sleeps)."""
    slot = LatestFrame()
    published, sleeps = [], []
    feed_loop(iter([_line(f) for f in driving_frames]), slot, lambda _m: None)  # EOF closes the slot
    publish_until_eof(slot, published.append, sleep=sleeps.append)
    return published, sleeps


def test_eof_publishes_rest_frames_before_exiting():
    # A live writer thread: one driving frame goes out, then stdin closes.
    slot = LatestFrame()
    published, sleeps = [], []
    driving = joy_frame(0.4, 0.0, 0.0)
    first_out = threading.Event()

    def publish(frame):
        published.append(frame)
        first_out.set()

    worker = threading.Thread(target=publish_until_eof, args=(slot, publish, sleeps.append))
    worker.start()
    slot.put(driving)
    assert first_out.wait(WAIT_S)
    slot.close()
    worker.join(WAIT_S)

    assert not worker.is_alive()
    rest = (list(REST_FRAME[0]), list(REST_FRAME[1]))
    assert published[0] == driving
    assert published[1:] == [rest] * REST_ON_EOF_FRAMES
    assert REST_ON_EOF_FRAMES > 0
    # paced at the remote's rate, between frames only
    assert sleeps == [1.0 / JOY_HZ] * (REST_ON_EOF_FRAMES - 1)


def test_eof_rest_frames_are_safe_frames():
    published, _ = _eof_run([joy_frame(0.4, 0.0, 0.0)])
    assert published, "EOF must publish something"
    assert all(is_safe_frame(*frame) for frame in published)
    assert tuple(map(list, published[-1])) == tuple(map(list, REST_FRAME))


def test_eof_rest_does_not_republish_a_stale_driving_frame():
    # feed_loop fills the slot with a driving frame and closes it before the
    # writer runs: the pending stick must be dropped, only rest goes out.
    published, _ = _eof_run([joy_frame(0.4, 0.0, 0.0), joy_frame(0.0, 0.5, 0.0)])
    rest = (list(REST_FRAME[0]), list(REST_FRAME[1]))
    assert published == [rest] * REST_ON_EOF_FRAMES


# --- final review minors 1 and 5 ---------------------------------------------


class _RecordingStream:
    def __init__(self, lock):
        self.lock = lock
        self.writes: list = []
        self.flushes = 0

    def write(self, text):
        self.writes.append((text, self.lock.locked()))
        return len(text)

    def flush(self):
        self.flushes += 1


def test_emit_writes_each_line_once_under_one_lock(monkeypatch):
    """print() writes the text and the newline separately; with the watcher,
    the feeder and main all emitting, lines interleaved and were dropped."""
    import sys

    import joy_publisher_process as jpp

    stream = _RecordingStream(jpp.EMIT_LOCK)
    monkeypatch.setattr(sys, "stdout", stream)
    jpp._emit({"readers": 1})
    jpp._emit({"foreign": True})

    assert stream.writes == [('{"readers": 1}\n', True), ('{"foreign": true}\n', True)]
    assert stream.flushes == 2


def test_concurrent_emits_never_interleave(monkeypatch):
    import io
    import sys

    import joy_publisher_process as jpp

    class SlowStream(io.StringIO):
        def write(self, text):  # yield mid-write, as a pipe can
            for ch in text:
                super().write(ch)
                time.sleep(0)
            return len(text)

    stream = SlowStream()
    monkeypatch.setattr(sys, "stdout", stream)
    threads = [
        threading.Thread(target=lambda i=i: [jpp._emit({"n": i, "k": k}) for k in range(20)])
        for i in range(4)
    ]
    for t in threads:
        t.start()
    for t in threads:
        t.join(WAIT_S)
    lines = stream.getvalue().splitlines()
    assert len(lines) == 80
    assert all(isinstance(json.loads(line), dict) for line in lines)


def test_the_child_takes_its_dds_domain_from_the_command_line():
    from joy_publisher_process import parse_args

    assert parse_args([]) == (False, 0)
    assert parse_args(["--domain", "7"]) == (False, 7)
    assert parse_args(["--probe", "--domain", "3"]) == (True, 3)
