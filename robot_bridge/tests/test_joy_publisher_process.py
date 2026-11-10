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
    STALE_FRAME_S,
    START_LISTEN_S,
    START_READER_WAIT_S,
    TIMED_OUT,
    ForeignSeen,
    LatestFrame,
    feed_loop,
    install_signal_policy,
    is_rest_frame,
    parse_frame_line,
    publish_loop,
    publish_until_eof,
    start_rest,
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


# --- the staleness watchdog: a stalled bridge must not leave a stick held -----
#
# Most of these drive publish_loop through a scripted slot, so what is pinned is
# the decision -- which timeout it waited with and what it published next --
# with no dependence on how threads happen to be scheduled.

REST = (list(REST_FRAME[0]), list(REST_FRAME[1]))
PERIOD = 1.0 / JOY_HZ


class ScriptedSlot:
    """`take` answers from a script and records the timeout each call used."""

    def __init__(self, script):
        self.script = list(script)
        self.timeouts = []

    def take(self, timeout=None):
        self.timeouts.append(timeout)
        assert self.script, "publish_loop took more than the script holds"
        answer = self.script.pop(0)
        assert not (answer is TIMED_OUT and timeout is None), "only a take with a timeout times out"
        return answer


def _run_loop(script, remote_recent=lambda: False):
    """publish_loop over a scripted slot; returns (events, slot)."""
    slot = ScriptedSlot(script)
    events = []
    publish_loop(slot, lambda f: events.append(("publish", f)), remote_recent=remote_recent,
                 emit=lambda m: events.append(("emit", m)))
    return events, slot


def _published(events):
    return [f for kind, f in events if kind == "publish"]


def _emitted(events):
    return [m for kind, m in events if kind == "emit"]


def test_the_stale_limit_is_about_three_missed_periods():
    assert 2 * PERIOD < STALE_FRAME_S < 4 * PERIOD


def test_is_rest_frame_knows_rest_from_a_stick():
    assert is_rest_frame(REST)
    assert is_rest_frame(parse_frame_line(_line(REST)))
    assert not is_rest_frame(joy_frame(0.0, 0.3, 0.0))


def test_the_watchdog_rests_after_a_stale_stick():
    stick = joy_frame(0.0, 0.5, 0.0)
    script = [stick, TIMED_OUT] + [TIMED_OUT] * (REST_ON_EOF_FRAMES - 1) + [None]
    events, slot = _run_loop(script)

    assert _published(events) == [stick] + [REST] * REST_ON_EOF_FRAMES
    assert _emitted(events) == [{"watchdog": "rested"}]
    # Waited STALE_FRAME_S only behind the stick, paced the rest at JOY_HZ, and
    # once rested went back to waiting without a limit: silence stays silent.
    assert slot.timeouts == [None, STALE_FRAME_S] + [PERIOD] * (REST_ON_EOF_FRAMES - 1) + [None]
    assert all(is_safe_frame(*f) for f in _published(events))


def test_the_watchdog_is_quiet_after_a_rest_frame():
    """The bridge ends every drive with rest frames then silence; that silence
    is how the remote gets /joy back, so it must stay silent."""
    events, slot = _run_loop([REST, None])
    assert _published(events) == [REST]
    assert _emitted(events) == []
    assert slot.timeouts == [None, None]


def test_the_watchdog_waits_while_frames_keep_arriving():
    sticks = [joy_frame(0.0, 0.3 + i / 10, 0.0) for i in range(3)]
    events, slot = _run_loop(sticks + [REST, None])
    assert _published(events) == sticks + [REST]
    assert _emitted(events) == []
    assert slot.timeouts == [None, STALE_FRAME_S, STALE_FRAME_S, STALE_FRAME_S, None]


def test_a_fresh_frame_mid_rest_ends_the_rest_and_goes_out_next():
    stick, fresh = joy_frame(0.0, 0.5, 0.0), joy_frame(0.3, 0.0, 0.0)
    # Two rest frames, then the recovered bridge's frame arrives during a pause.
    events, slot = _run_loop([stick, TIMED_OUT, TIMED_OUT, fresh, None])

    assert events == [
        ("publish", stick),
        ("publish", REST),
        ("publish", REST),
        ("publish", fresh),
        ("emit", {"watchdog": "rested"}),  # reported after the bridge's frame, never before
    ]
    # The fresh frame is a stick, so the watchdog is armed behind it again.
    assert slot.timeouts == [None, STALE_FRAME_S, PERIOD, PERIOD, STALE_FRAME_S]


def test_the_watchdog_yields_to_a_live_remote():
    stick = joy_frame(0.0, 0.5, 0.0)
    events, slot = _run_loop([stick, TIMED_OUT, None], remote_recent=lambda: True)
    assert _published(events) == [stick]
    assert _emitted(events) == [{"watchdog": "remote"}]
    # One trip, not a trip every STALE_FRAME_S while the remote drives.
    assert slot.timeouts == [None, STALE_FRAME_S, None]


def test_the_watchdog_rest_stops_the_moment_the_remote_appears():
    stick = joy_frame(0.0, 0.5, 0.0)
    live = {"remote": False}
    # The trip, three paced pauses (the third ends on the remote), then EOF.
    slot = ScriptedSlot([stick, TIMED_OUT, TIMED_OUT, TIMED_OUT, TIMED_OUT, None])
    published, emitted = [], []

    def publish(frame):
        published.append(frame)
        if len(published) == 4:  # the stick and three rest frames
            live["remote"] = True

    publish_loop(slot, publish, remote_recent=lambda: live["remote"], emit=emitted.append)
    assert published == [stick, REST, REST, REST]
    assert emitted == [{"watchdog": "rested"}]
    assert slot.timeouts[-1] is None


def test_one_watchdog_line_per_trip():
    one, two = joy_frame(0.0, 0.5, 0.0), joy_frame(0.0, -0.5, 0.0)
    pauses = [TIMED_OUT] * (REST_ON_EOF_FRAMES - 1)
    events, _ = _run_loop([one, TIMED_OUT, *pauses, two, TIMED_OUT, *pauses, None])
    assert _emitted(events) == [{"watchdog": "rested"}, {"watchdog": "rested"}]
    assert _published(events) == (
        [one] + [REST] * REST_ON_EOF_FRAMES + [two] + [REST] * REST_ON_EOF_FRAMES
    )


def test_eof_mid_watchdog_rest_still_rests_on_eof():
    stick = joy_frame(0.0, 0.5, 0.0)
    slot = ScriptedSlot([stick, TIMED_OUT, TIMED_OUT, None])
    published, emitted = [], []
    publish_until_eof(slot, published.append, sleep=lambda _s: None, emit=emitted.append)
    assert published == [stick, REST, REST] + [REST] * REST_ON_EOF_FRAMES
    assert emitted == [{"watchdog": "rested"}]


# The real slot, with a short limit: the timeout path end to end. Nothing else
# puts a frame, so the only timing these depend on is a timeout expiring.


def test_latest_frame_take_times_out_with_a_sentinel_not_none():
    slot = LatestFrame()
    assert slot.take(timeout=0.01) is TIMED_OUT
    slot.put(REST)
    assert slot.take(timeout=0.01) == REST
    slot.close()
    assert slot.take(timeout=0.01) is None


def test_latest_frame_take_wakes_on_a_put_before_its_timeout():
    slot = LatestFrame()
    got = []
    worker = threading.Thread(target=lambda: got.append(slot.take(timeout=WAIT_S)))
    worker.start()
    started = time.monotonic()
    slot.put(REST)
    worker.join(WAIT_S)
    assert got == [REST]
    assert time.monotonic() - started < WAIT_S / 2


def test_latest_frame_pending_and_wait():
    slot = LatestFrame()
    assert not slot.pending()
    slot.wait(0.01)  # returns on its timeout
    slot.put(REST)
    assert slot.pending()
    started = time.monotonic()
    slot.wait(WAIT_S)  # returns at once: a frame is waiting
    assert time.monotonic() - started < WAIT_S / 2
    assert slot.take() == REST
    slot.close()
    assert slot.pending()  # input closed counts: there is news to act on


def test_the_watchdog_rests_with_the_real_slot():
    slot = LatestFrame()
    stick = joy_frame(0.0, 0.5, 0.0)
    published, emitted = [], []

    def publish(frame):
        published.append(frame)
        if len(published) == 3:  # the stick and two rest frames: enough
            slot.close()

    slot.put(stick)
    publish_loop(slot, publish, emit=emitted.append, stale_s=0.01)
    assert published == [stick, REST, REST]
    assert emitted == [{"watchdog": "rested"}]


def test_a_fresh_frame_ends_the_rest_with_the_real_slot():
    slot = LatestFrame()
    stick, fresh = joy_frame(0.0, 0.5, 0.0), joy_frame(0.3, 0.0, 0.0)
    published = []

    def publish(frame):
        published.append(frame)
        if len(published) == 2:  # first rest frame out: the bridge recovers
            slot.put(fresh)
        if frame == fresh:
            slot.close()

    slot.put(stick)
    publish_loop(slot, publish, emit=lambda _m: None, stale_s=0.01)
    assert published == [stick, REST, fresh]


# --- the start rest: a new child rests what a killed one left on a stick ------


class FakeTime:
    def __init__(self):
        self.t = 0.0
        self.sleeps = []

    def clock(self):
        return self.t

    def sleep(self, s):
        self.sleeps.append(s)
        self.t += s


def _start(readers=lambda: 1, remote_recent=lambda: False, pending=lambda: False, ft=None):
    """start_rest on a fake clock; returns (sent, [(time, frame)], ft)."""
    ft = ft or FakeTime()
    published = []
    sent = start_rest(lambda f: published.append((ft.t, f)), readers=readers,
                      remote_recent=remote_recent, frame_pending=pending,
                      sleep=ft.sleep, clock=ft.clock)
    return sent, published, ft


def test_the_start_rest_rests_once_with_a_reader_and_no_remote():
    sent, published, _ = _start()
    assert sent == REST_ON_EOF_FRAMES
    assert [f for _t, f in published] == [REST] * REST_ON_EOF_FRAMES
    # It listened for the remote before the first frame went out.
    assert published[0][0] >= START_LISTEN_S


def test_the_start_rest_is_paced_at_joy_hz():
    _sent, published, _ = _start()
    gaps = [b - a for (a, _f), (b, _g) in zip(published, published[1:], strict=False)]
    assert gaps and all(abs(g - PERIOD) < 1e-9 for g in gaps)


def test_the_start_rest_is_skipped_while_the_remote_is_live():
    sent, published, _ = _start(remote_recent=lambda: True)
    assert (sent, published) == (0, [])


def test_the_start_rest_is_skipped_if_the_remote_is_heard_while_listening():
    ft = FakeTime()
    sent, published, _ = _start(remote_recent=lambda: ft.t >= START_LISTEN_S / 2, ft=ft)
    assert (sent, published) == (0, [])


def test_the_start_rest_stops_when_the_remote_appears_mid_rest():
    ft = FakeTime()
    published = []
    sent = start_rest(published.append, readers=lambda: 1,
                      remote_recent=lambda: len(published) >= 2, frame_pending=lambda: False,
                      sleep=ft.sleep, clock=ft.clock)
    assert sent == 2 and published == [REST, REST]


def test_the_start_rest_gives_up_when_no_reader_matches_in_time():
    sent, published, ft = _start(readers=lambda: 0)
    assert (sent, published) == (0, [])
    assert START_READER_WAIT_S <= ft.t <= START_READER_WAIT_S + 0.1


def test_the_start_rest_waits_for_a_late_reader():
    ft = FakeTime()
    sent, published, _ = _start(readers=lambda: 1 if ft.t >= 1.0 else 0, ft=ft)
    assert sent == REST_ON_EOF_FRAMES
    assert published[0][0] >= 1.0 + START_LISTEN_S


def test_a_frame_already_waiting_cancels_the_start_rest():
    sent, published, ft = _start(pending=lambda: True)
    assert (sent, published, ft.sleeps) == (0, [], [])


def test_a_frame_during_the_reader_wait_ends_the_start_rest():
    ft = FakeTime()
    sent, published, _ = _start(readers=lambda: 0, pending=lambda: ft.t >= 0.5, ft=ft)
    assert (sent, published) == (0, [])
    assert ft.t < 0.6


def test_a_frame_during_the_listen_ends_the_start_rest():
    ft = FakeTime()
    sent, published, _ = _start(pending=lambda: ft.t >= START_LISTEN_S / 2, ft=ft)
    assert (sent, published) == (0, [])


def test_a_frame_mid_start_rest_ends_it():
    ft = FakeTime()
    published = []
    sent = start_rest(published.append, readers=lambda: 1, remote_recent=lambda: False,
                      frame_pending=lambda: len(published) >= 3, sleep=ft.sleep, clock=ft.clock)
    assert sent == 3 and published == [REST] * 3


def test_the_start_rest_hands_over_to_the_bridges_frame_on_one_thread():
    """With the real slot: a frame that lands mid-rest wakes the pause at once,
    ends the start rest, and is the next thing the same thread publishes."""
    slot = LatestFrame()
    fresh = joy_frame(0.3, 0.0, 0.0)
    published = []

    def publish(frame):
        published.append(frame)
        if len(published) == 2:
            slot.put(fresh)
        if frame == fresh:
            slot.close()

    sent = start_rest(publish, readers=lambda: 1, remote_recent=lambda: False,
                      frame_pending=slot.pending, sleep=slot.wait, listen_s=0.0)
    assert sent == 2
    publish_loop(slot, publish, emit=lambda _m: None)
    assert published == [REST, REST, fresh]


def test_main_never_start_rests_in_probe_mode_and_does_it_before_the_loop():
    import inspect

    import joy_publisher_process

    source = inspect.getsource(joy_publisher_process.main)
    probe_return = source.index('return 0 if matched["n"] >= 1 else 2')
    feeder = source.index("target=feed_loop")
    rest = source.index("start_rest(")
    loop = source.index("publish_until_eof(")
    # Probe returns first and publishes nothing; the feeder runs before the
    # start rest so a frame arriving during it is seen; one thread does both.
    assert probe_return < feeder < rest < loop
    assert '_emit({"start_rest":' in source
