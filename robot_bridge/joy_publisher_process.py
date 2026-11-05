"""The /joy publisher child process.

The bridge spawns this as a script and feeds it frames on stdin, so the bridge
itself never imports cyclonedds: it already loads Dobot's own CycloneDDS through
dds_middleware_python, and this process needs its own CYCLONEDDS_HOME and
LD_LIBRARY_PATH (see JOY_CYCLONEDDS_HOME).

stdin  one JSON object per line, {"axes": [8 floats], "buttons": [11 ints]}.
       Each valid line is published once -- the bridge owns the timing. End of
       input ends the process.
stdout JSON lines: {"ready": true} once the writer and reader exist,
       {"readers": n} whenever the matched-reader count changes,
       {"foreign": true} (at most every 0.25 s) while samples from another
       writer arrive, {"rejected": "<reason>"} for a line it refused.

`--probe` waits up to 3 s for a matched reader, prints {"readers": n}, exits 0
if n >= 1 else 2, and publishes nothing.

Only the pure `parse_frame_line` is unit-tested; the DDS half needs cyclonedds
and the robot, and has been exercised only by the 2026-11-04 spike.
"""
import json
import os
import sys
import threading
import time

from joy_mapping import JOY_AXES, JOY_BUTTONS, is_safe_frame

TOPIC = "rt/joy"
FRAME_ID = "joy"
FOREIGN_REPORT_S = 0.25
PROBE_WAIT_S = 3.0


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


def _emit(obj: dict) -> None:
    print(json.dumps(obj), flush=True)


def watch_loop(take, readers, emit, fail, sleep=time.sleep, clock=time.monotonic) -> None:
    """Report matched-reader changes and foreign samples until something raises.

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
                if now - last_reported >= FOREIGN_REPORT_S:
                    last_reported = now
                    emit({"foreign": True})
            sleep(0.02)
    except BaseException as exc:
        fail(exc)


def main() -> int:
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

    probe = "--probe" in sys.argv[1:]

    dp = DomainParticipant(0)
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

    def watch() -> None:
        watch_loop(lambda: reader.take(N=16), lambda: matched["n"], _emit, die)

    threading.Thread(target=watch, daemon=True).start()
    _emit({"ready": True})

    # stdin is read on this thread and each valid line is published at once.
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        parsed = parse_frame_line(line)
        if isinstance(parsed, str):
            _emit({"rejected": parsed})
            continue
        axes, buttons = parsed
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
    return 0


if __name__ == "__main__":
    sys.exit(main())
