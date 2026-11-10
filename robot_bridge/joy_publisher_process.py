"""The /joy publisher child process.

The bridge spawns this as a script and feeds it frames on stdin, so the bridge
itself never imports cyclonedds: it already loads Dobot's own CycloneDDS through
dds_middleware_python, and this process needs its own CYCLONEDDS_HOME and
LD_LIBRARY_PATH (see JOY_CYCLONEDDS_HOME).

stdin  one JSON object per line, {"axes": [8 floats], "buttons": [11 ints]}.
       Latest wins: a reader thread keeps only the newest valid frame, and the
       writer publishes whatever is newest when it is free. Frames that arrive
       during a slow write are skipped, never queued -- a FIFO behind a Reliable
       write (up to 100 ms each) would deliver seconds of stale sticks before
       the bridge's rest frames. The bridge owns the timing. End of input ends
       the process. Nothing *pending* is published after it -- a queued stale
       stick must never go out -- but REST_ON_EOF_FRAMES rest frames do, at
       JOY_HZ. A SIGTERMed bridge has already rested the robot; a SIGKILLed
       one has not, and if the robot latches its last stick (as it does
       /planner/vel_cmd) this child is the only thing left alive to stop it.
       Two rules keep that rest honest (final review I1): this child ignores
       SIGINT (`install_signal_policy`), because systemd's KillSignal=SIGINT
       reaches the whole cgroup and would end it before the EOF; and the rest
       is skipped -- or cut short -- while the handheld remote has been heard
       within FOREIGN_REST_SKIP_S, because the remote wins.
       A bridge that stalls without dying (a hung event loop, SIGSTOP) sends
       no EOF, so a staleness watchdog covers it: when the last frame published
       was a stick and nothing new arrives within STALE_FRAME_S, the same rest
       goes out, under the same remote rule, and a fresh frame from the bridge
       ends it at once and is published next. After a rest frame the watchdog
       does nothing -- rest then silence is how every drive ends, and that
       silence leaves /joy to the remote.
       At start, before any frame from the bridge, the same rest goes out once
       (`start_rest`): a child killed outright never ran its EOF rest, and the
       robot may still hold its last stick. Only once a reader has matched
       (within START_READER_WAIT_S) and the remote has not been heard for
       START_LISTEN_S; a frame from the bridge ends it at once. Never in --probe.
stdout JSON lines: {"ready": true} once the writer and reader exist,
       {"readers": n} whenever the matched-reader count changes,
       {"foreign": true} (at most every 0.25 s) while samples from another
       writer arrive, {"rejected": "<reason>"} for a line it refused,
       {"start_rest": n} once after ready, with the rest frames the start rest
       published (0 if skipped), and {"watchdog": "rested"} once per watchdog
       trip -- {"watchdog": "remote"} when the remote was live and nothing was
       published. Either watchdog line means the bridge stalled mid-drive.

Every stdout line is written whole, by `_emit`, under one lock: the watcher, the
stdin feeder and the main thread all emit, and print() writes the text and the
newline separately, so lines could interleave and the bridge would drop them.

`--domain N` joins DDS domain N (the bridge's DDS_DOMAIN_ID; default 0).
`--probe` waits up to 3 s for a matched reader, prints {"readers": n}, exits 0
if n >= 1 else 2, and publishes nothing.

There is one publishing thread, main: it runs the start rest, then the loop, the
watchdog rest inside it and the EOF rest after it, so no two rests and no rest
and bridge frame can interleave.

`parse_frame_line`, the latest-wins slot and its two loops, the three rests and
the watcher are unit-tested; the DDS half needs cyclonedds and the robot, and has been exercised
only by the 2026-11-04 spike.
"""
import json
import os
import signal
import sys
import threading
import time

from joy_mapping import JOY_AXES, JOY_BUTTONS, JOY_HZ, REST_FRAME, is_safe_frame

TOPIC = "rt/joy"
FRAME_ID = "joy"
FOREIGN_REPORT_S = 0.25
PROBE_WAIT_S = 3.0
REST_ON_EOF_FRAMES = 11  # 0.5 s at JOY_HZ
# A foreign /joy sample this recent means the handheld remote is live, and the
# EOF rest is skipped. The same span the bridge uses: JoyLink's default
# foreign_window_s, for which it reads the remote as active after the last
# {"foreign": true} report (and those are sent every FOREIGN_REPORT_S while the
# remote publishes).
FOREIGN_REST_SKIP_S = 1.0
# A stick with nothing behind it for this long means the bridge has stalled
# mid-drive, and the child rests the robot itself. About three missed periods at
# JOY_HZ (45 ms each): one late frame is jitter, three in a row is not.
STALE_FRAME_S = 0.15
# The start rest waits this long for the robot's reader to match, as --probe
# does, then listens this long for the remote before publishing anything.
START_READER_WAIT_S = PROBE_WAIT_S
START_LISTEN_S = 0.3
START_POLL_S = 0.05


def parse_frame_line(line: str) -> "tuple[list[float], list[int]] | str":
    """The frame on this line, or the reason it is refused.

    A frame that is not exactly what `joy_frame` could build is refused here,
    so nothing unsafe is ever handed to the writer.
    """
    try:
        obj = json.loads(line)
    except ValueError:
        return "not json"
    if not isinstance(obj, dict):
        return "not an object"
    axes, buttons = obj.get("axes"), obj.get("buttons")
    if not isinstance(axes, list) or not isinstance(buttons, list):
        return "axes and buttons must be lists"
    if len(axes) != JOY_AXES or len(buttons) != JOY_BUTTONS:
        return f"need {JOY_AXES} axes and {JOY_BUTTONS} buttons"
    # bool is an int subclass; a true/false in a frame is a bug, not a value.
    if not all(type(a) in (int, float) for a in axes) or not all(type(b) is int for b in buttons):
        return "axes must be numbers and buttons integers"
    axes = [float(a) for a in axes]
    if not is_safe_frame(axes, buttons):
        return "unsafe frame"
    return axes, buttons


def is_rest_frame(frame) -> bool:
    axes, buttons = frame
    return list(axes) == list(REST_FRAME[0]) and list(buttons) == list(REST_FRAME[1])


# What `take` returns when its timeout passes with nothing new. Not None: None
# already means input closed, and the two lead to different rests.
TIMED_OUT = object()


class LatestFrame:
    """A one-frame slot: `put` overwrites, `take` blocks for the newest."""

    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._frame = None
        self._closed = False

    def put(self, frame) -> None:
        with self._cond:
            self._frame = frame
            self._cond.notify()

    def close(self) -> None:
        with self._cond:
            self._closed = True
            self._cond.notify()

    def _news(self) -> bool:
        return self._frame is not None or self._closed

    def pending(self) -> bool:
        """True when `take` would return at once: a frame waits, or input closed."""
        with self._cond:
            return self._news()

    def wait(self, timeout: float) -> None:
        """Sleep up to `timeout`, waking early once `pending` is true."""
        with self._cond:
            self._cond.wait_for(self._news, timeout)

    def take(self, timeout: "float | None" = None):
        """The newest unpublished frame; None once closed (pending dropped);
        TIMED_OUT if `timeout` passes first. No timeout waits for ever."""
        with self._cond:
            if not self._cond.wait_for(self._news, timeout):
                return TIMED_OUT
            if self._closed:
                return None
            frame, self._frame = self._frame, None
            return frame


def feed_loop(lines, slot: LatestFrame, emit) -> None:
    """Parse stdin lines into the slot; refused lines are reported, not kept."""
    try:
        for line in lines:
            line = line.strip()
            if not line:
                continue
            parsed = parse_frame_line(line)
            if isinstance(parsed, str):
                emit({"rejected": parsed})
            else:
                slot.put(parsed)
    finally:
        slot.close()


def publish_loop(slot: LatestFrame, publish, remote_recent=lambda: False,
                 emit=lambda _m: None, stale_s: float = STALE_FRAME_S) -> None:
    """Publish the newest frame each time the writer is free, until closed.

    The staleness watchdog lives here because only this loop knows what went
    out last. Behind a stick, no new frame within `stale_s` means the bridge
    has stalled mid-drive -- its loop hung or was stopped, stdin still open, so
    no EOF ever comes -- and the robot may hold that stick, so rest it as EOF
    would. Behind a rest frame, silence is the bridge's normal end of a drive
    and is what hands /joy back to the remote, so it is left silent.
    """
    armed = False  # the last frame published was a stick
    while True:
        frame = slot.take(stale_s if armed else None)
        report = None
        if frame is TIMED_OUT:
            frame, report = _watchdog_rest(slot, publish, remote_recent)
        got_frame = frame is not None and frame is not TIMED_OUT
        if got_frame:
            publish(frame)
        armed = got_frame and not is_rest_frame(frame)
        # After the bridge's frame, never before it: a bridge that recovered
        # mid-rest must not wait behind a stdout write.
        if report is not None:
            emit(report)
        if frame is None:
            return


def _watchdog_rest(slot: LatestFrame, publish, remote_recent):
    """One watchdog trip: rest frames until they run out, the remote is heard,
    or the bridge speaks again. Returns what the bridge said (a frame, None for
    EOF, or TIMED_OUT for nothing) and the one report line for the trip."""
    news = []

    def pause(seconds: float) -> bool:
        got = slot.take(seconds)
        if got is TIMED_OUT:
            return False
        news.append(got)
        return True

    sent = rest_frames(publish, pause, remote_recent)
    return (news[0] if news else TIMED_OUT), {"watchdog": "rested" if sent else "remote"}


class ForeignSeen:
    """When another /joy writer -- the handheld remote -- was last heard.

    The watcher notes every foreign sample (not only the ones it reports, which
    are rate-limited); the EOF rest asks whether one is recent. Thread-safe:
    the watcher and the writer are different threads.
    """

    def __init__(self, window_s: float = FOREIGN_REST_SKIP_S) -> None:
        self._lock = threading.Lock()
        self._last: "float | None" = None
        self._window_s = window_s

    def note(self, now: float) -> None:
        with self._lock:
            self._last = now

    def recent(self, now: float) -> bool:
        with self._lock:
            return self._last is not None and now - self._last <= self._window_s


def rest_frames(publish, pause, remote_recent) -> int:
    """Publish up to REST_ON_EOF_FRAMES rest frames at JOY_HZ; return how many.

    `pause(s)` waits between frames (not after the last) and returns True to
    end the rest early: the bridge has spoken again, and its newest frame wins.
    The remote is asked before every frame -- none at all, or no more, once it
    is live: the remote wins, and rest frames would fight the person holding it.
    The EOF rest, the watchdog and the start rest all go through here.
    """
    rest = (list(REST_FRAME[0]), list(REST_FRAME[1]))
    sent = 0
    for i in range(REST_ON_EOF_FRAMES):
        if i and pause(1.0 / JOY_HZ):
            break
        if remote_recent():
            break
        publish(rest)
        sent += 1
    return sent


def rest_on_eof(publish, sleep=time.sleep, remote_recent=lambda: False) -> None:
    """`rest_frames`, never cut short by the bridge: after EOF it cannot speak."""

    def pause(seconds: float) -> bool:
        sleep(seconds)
        return False

    rest_frames(publish, pause, remote_recent)


def publish_until_eof(slot: LatestFrame, publish, sleep=time.sleep, remote_recent=lambda: False,
                      emit=lambda _m: None, stale_s: float = STALE_FRAME_S) -> None:
    """`publish_loop`, then the rest frames a dead parent can no longer send."""
    publish_loop(slot, publish, remote_recent, emit, stale_s)
    rest_on_eof(publish, sleep, remote_recent)


def start_rest(publish, readers, remote_recent, frame_pending, sleep=time.sleep,
               clock=time.monotonic, reader_wait_s: float = START_READER_WAIT_S,
               listen_s: float = START_LISTEN_S, poll_s: float = START_POLL_S) -> int:
    """Rest the robot once at startup; return how many rest frames went out.

    A child killed outright (SIGKILL, OOM) never ran its EOF rest, so the robot
    may still hold the stick it last published; the next child rests it. Only
    with the robot's reader matched -- otherwise nobody hears it -- and only
    after `listen_s` without the remote, because the remote wins. The bridge
    comes first: whatever `frame_pending` reports, checked before the start and
    after every sleep, ends this at once. In main, `sleep` is the slot's wait,
    which wakes on a put, so a frame from the bridge is never held back a poll.
    """
    if frame_pending():
        return 0
    deadline = clock() + reader_wait_s
    while readers() < 1:
        if clock() >= deadline:
            return 0
        sleep(poll_s)
        if frame_pending():
            return 0
    listen_until = clock() + listen_s
    while clock() < listen_until:
        if remote_recent():
            return 0
        sleep(poll_s)
        if frame_pending():
            return 0

    def pause(seconds: float) -> bool:
        sleep(seconds)
        return frame_pending()

    return rest_frames(publish, pause, remote_recent)


def install_signal_policy() -> None:
    """Ignore SIGINT (final review I1).

    deploy/roverhub-bridge.service stops the bridge with KillSignal=SIGINT and
    the default KillMode=control-group, so systemd sends SIGINT to every
    process in the unit -- this child included -- and Ctrl+C in a terminal
    reaches the whole foreground process group. Python's default SIGINT
    handler would raise KeyboardInterrupt here and exit before the EOF rest,
    on exactly the stop the bridge's own shutdown rests through this child.
    Ignored, the child lives until the dying bridge closes its stdin, and that
    EOF drives the rest. SIGTERM and SIGKILL are untouched: a terminate()d or
    killed child still ends at once.
    """
    signal.signal(signal.SIGINT, signal.SIG_IGN)


EMIT_LOCK = threading.Lock()


def _emit(obj: dict) -> None:
    """One JSON line, written in a single write under EMIT_LOCK."""
    line = json.dumps(obj) + "\n"
    with EMIT_LOCK:
        sys.stdout.write(line)
        sys.stdout.flush()


def parse_args(argv: "list[str]") -> "tuple[bool, int]":
    """(probe, domain_id) from the command line."""
    import argparse

    parser = argparse.ArgumentParser(prog="joy_publisher_process")
    parser.add_argument("--probe", action="store_true")
    parser.add_argument("--domain", type=int, default=0)
    args = parser.parse_args(argv)
    return args.probe, args.domain


def watch_loop(take, readers, emit, fail, sleep=time.sleep, clock=time.monotonic,
               seen: "ForeignSeen | None" = None) -> None:
    """Report matched-reader changes and foreign samples until something raises.
    Every foreign sample is also noted in `seen`, for the EOF rest.

    Any exception goes to `fail` and ends the loop: silently losing this thread
    would read as "no other writer", the unsafe direction.
    """
    last_reported = 0.0
    last_readers = None
    try:
        while True:
            n = readers()
            if n != last_readers:
                last_readers = n
                emit({"readers": n})
            if take():
                now = clock()
                if seen is not None:
                    seen.note(now)
                if now - last_reported >= FOREIGN_REPORT_S:
                    last_reported = now
                    emit({"foreign": True})
            sleep(0.02)
    except BaseException as exc:
        fail(exc)


def main() -> int:
    # First, before anything that can take time: a SIGINT for the whole
    # cgroup or process group must not end this child before its EOF rest.
    install_signal_policy()

    # Imported here, never at module level: the bridge imports this module's
    # helpers and must stay free of cyclonedds.
    from dataclasses import dataclass, field

    from cyclonedds.core import Listener, Policy, Qos
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.idl import IdlStruct
    from cyclonedds.idl.types import float32, int32, sequence, uint32
    from cyclonedds.pub import DataWriter
    from cyclonedds.sub import DataReader
    from cyclonedds.topic import Topic

    # ROS 2 maps /joy to "rt/joy" and sensor_msgs/msg/Joy to the typenames
    # below. Names and field types must match exactly or the robot's reader
    # silently never matches.
    @dataclass
    class Time_(IdlStruct, typename="builtin_interfaces::msg::dds_::Time_"):
        sec: int32 = 0
        nanosec: uint32 = 0

    @dataclass
    class Header_(IdlStruct, typename="std_msgs::msg::dds_::Header_"):
        stamp: Time_ = field(default_factory=Time_)
        frame_id: str = ""

    @dataclass
    class Joy_(IdlStruct, typename="sensor_msgs::msg::dds_::Joy_"):
        header: Header_ = field(default_factory=Header_)
        axes: sequence[float32] = field(default_factory=list)
        buttons: sequence[int32] = field(default_factory=list)

    probe, domain_id = parse_args(sys.argv[1:])

    dp = DomainParticipant(domain_id)
    topic = Topic(dp, TOPIC, Joy_)
    qos = Qos(
        Policy.Reliability.Reliable(max_blocking_time=100_000_000),
        Policy.History.KeepLast(10),
        Policy.Durability.Volatile,
    )

    matched = {"n": 0}

    def on_matched(_writer, status):
        matched["n"] = status.current_count

    writer = DataWriter(dp, topic, qos=qos, listener=Listener(on_publication_matched=on_matched))

    if probe:
        deadline = time.monotonic() + PROBE_WAIT_S
        while time.monotonic() < deadline and matched["n"] == 0:
            time.sleep(0.05)
        _emit({"readers": matched["n"]})
        return 0 if matched["n"] >= 1 else 2

    # Anything this reader takes came from another writer: IgnoreLocal drops
    # our own participant's samples. That is how the bridge learns the handheld
    # remote (or anything else) is publishing /joy too.
    reader_qos = Qos(
        Policy.Reliability.Reliable(max_blocking_time=100_000_000),
        Policy.History.KeepLast(10),
        Policy.Durability.Volatile,
        Policy.IgnoreLocal.Participant,
    )
    reader = DataReader(dp, topic, qos=reader_qos)

    def die(exc: BaseException) -> None:
        # A dead watcher would leave the bridge believing no remote is
        # publishing, so take the whole child down and let it fall back to gRPC.
        print(f"joy watcher failed: {exc!r}", file=sys.stderr, flush=True)
        os._exit(1)

    seen = ForeignSeen()

    def watch() -> None:
        watch_loop(lambda: reader.take(N=16), lambda: matched["n"], _emit, die, seen=seen)

    # "ready" first: the watcher emits from its own thread as soon as it runs.
    _emit({"ready": True})
    threading.Thread(target=watch, daemon=True).start()

    def publish(frame) -> None:
        axes, buttons = frame
        now = time.time()
        writer.write(
            Joy_(
                header=Header_(
                    stamp=Time_(sec=int(now), nanosec=int((now % 1) * 1e9)),
                    frame_id=FRAME_ID,
                ),
                axes=axes,
                buttons=buttons,
            )
        )

    # stdin is read on its own thread so a slow write never backs up the pipe;
    # this thread only ever publishes the newest frame.
    slot = LatestFrame()
    threading.Thread(target=feed_loop, args=(sys.stdin, slot, _emit), daemon=True).start()

    def remote_recent() -> bool:
        return seen.recent(time.monotonic())

    # This thread is the only one that publishes. The start rest runs on it
    # before the loop, so a rest frame and one of the bridge's can never
    # interleave; the feeder is already filling the slot, and a frame landing
    # meanwhile wakes slot.wait, ends the start rest and goes out next.
    sent = start_rest(publish, lambda: matched["n"], remote_recent, slot.pending, sleep=slot.wait)
    _emit({"start_rest": sent})
    publish_until_eof(slot, publish, remote_recent=remote_recent, emit=_emit)
    return 0


if __name__ == "__main__":
    sys.exit(main())
