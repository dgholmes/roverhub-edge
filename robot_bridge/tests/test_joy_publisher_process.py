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
    FOREIGN_REST_SKIP_S,
    REST_ON_EOF_FRAMES,
    ForeignSeen,
    LatestFrame,
    feed_loop,
    install_signal_policy,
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
            raise RuntimeError("end") from None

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


# --- final review I1: the EOF rest survives SIGINT, and yields to the remote ---


def test_the_signal_policy_ignores_sigint():
    """systemd's KillSignal=SIGINT reaches every process in the unit's cgroup
    (and Ctrl+C the terminal's whole foreground group). The child must outlive
    it: the dying bridge's stdin EOF is what drives the rest."""
    import signal

    before = signal.getsignal(signal.SIGINT)
    try:
        install_signal_policy()
        assert signal.getsignal(signal.SIGINT) is signal.SIG_IGN
    finally:
        signal.signal(signal.SIGINT, before)


def test_main_installs_the_signal_policy_before_anything_else():
    import inspect

    import joy_publisher_process

    source = inspect.getsource(joy_publisher_process.main)
    assert source.index("install_signal_policy()") < source.index("from cyclonedds")
    # SIGTERM is left alone: a terminate()d child still ends at once.
    assert "signal.SIGTERM" not in inspect.getsource(install_signal_policy)


def test_foreign_seen_is_recent_only_within_the_window():
    seen = ForeignSeen()
    assert not seen.recent(100.0)
    seen.note(100.0)
    assert seen.recent(100.0 + FOREIGN_REST_SKIP_S)
    assert not seen.recent(100.0 + FOREIGN_REST_SKIP_S + 0.01)


def test_the_skip_window_matches_the_bridges_remote_window():
    # JoyLink treats the remote as active for foreign_window_s after the last
    # foreign report; the child uses the same span for "the remote is live".
    import inspect

    from joy_link import JoyLink

    default = inspect.signature(JoyLink.__init__).parameters["foreign_window_s"].default
    assert FOREIGN_REST_SKIP_S == default


def test_the_watcher_notes_every_foreign_sample_not_just_reported_ones():
    seen = ForeignSeen()
    times = iter([10.0, 10.1, 10.2])
    ticks = iter([True, True, True])

    def take():
        try:
            return next(ticks)
        except StopIteration:
            raise RuntimeError("end") from None

    watch_loop(take, lambda: 1, lambda _m: None, lambda _e: None, sleep=lambda _s: None,
               clock=lambda: next(times), seen=seen)
    # Reported at most every 0.25 s, but the last sample (10.2) is what counts.
    assert seen.recent(10.2 + FOREIGN_REST_SKIP_S)
    assert not seen.recent(10.2 + FOREIGN_REST_SKIP_S + 0.01)


def test_eof_with_the_remote_live_publishes_no_rest_frames():
    """The remote wins: rest frames against a person driving would fight them."""
    slot = LatestFrame()
    slot.close()
    published = []
    publish_until_eof(slot, published.append, sleep=lambda _s: None, remote_recent=lambda: True)
    assert published == []


def test_the_eof_rest_stops_the_moment_the_remote_appears():
    slot = LatestFrame()
    slot.close()
    published = []
    live = {"remote": False}

    def publish(frame):
        published.append(frame)
        if len(published) == 3:
            live["remote"] = True

    publish_until_eof(slot, publish, sleep=lambda _s: None, remote_recent=lambda: live["remote"])
    assert len(published) == 3


def test_eof_with_the_remote_quiet_still_rests():
    slot = LatestFrame()
    slot.close()
    published = []
    publish_until_eof(slot, published.append, sleep=lambda _s: None, remote_recent=lambda: False)
    assert len(published) == REST_ON_EOF_FRAMES
