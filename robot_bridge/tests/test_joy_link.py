"""JoyLink: the bridge's handle on the /joy publisher child.

The safety-relevant property is that anything wrong with the child reads as
"unavailable", so the caller falls back to gRPC instead of driving into a pipe
nobody is reading.
"""
import asyncio
import json
import logging


from joy_link import MAX_BACKLOG_BYTES, JoyLink

AXES = [0.0, 0.5, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0]
BUTTONS = [0] * 11


class FakeTransport:
    def __init__(self):
        self.buffered = 0

    def get_write_buffer_size(self):
        return self.buffered


class FakeStdin:
    def __init__(self, fail=None):
        self.written: list[bytes] = []
        self.fail = fail
        self.transport = FakeTransport()
        self.stall = False

    def write(self, data):
        if self.fail:
            raise self.fail
        self.written.append(data)

    async def drain(self):
        if self.fail:
            raise self.fail
        if self.stall:
            await asyncio.Event().wait()


class FakeStdout:
    def __init__(self):
        self.queue: asyncio.Queue = asyncio.Queue()

    async def readline(self):
        return await self.queue.get()


class FakeProcess:
    def __init__(self, stdin_fail=None):
        self.stdin = FakeStdin(stdin_fail)
        self.stdout = FakeStdout()
        self.returncode = None
        self.killed = False

    def say(self, obj):
        self.stdout.queue.put_nowait((json.dumps(obj) + "\n").encode())

    def raw(self, line: bytes):
        self.stdout.queue.put_nowait(line)

    def die(self, code=1):
        self.returncode = code
        self.stdout.queue.put_nowait(b"")  # EOF

    def kill(self):
        self.killed = True
        if self.returncode is None:
            self.die(-9)


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


async def settle():
    for _ in range(5):
        await asyncio.sleep(0)


async def make(proc=None, clock=None):
    proc = proc or FakeProcess()

    async def spawn():
        return proc

    link = JoyLink(spawn, clock=clock or Clock())
    await link.start()
    return link, proc


async def test_not_available_until_ready():
    link, proc = await make()
    assert not link.available
    assert await link.publish(AXES, BUTTONS) is False
    assert proc.stdin.written == []
    proc.say({"ready": True})
    await settle()
    assert link.available
    await link.close()


async def test_publish_writes_one_json_line_per_frame():
    link, proc = await make()
    proc.say({"ready": True})
    await settle()
    assert await link.publish(AXES, BUTTONS) is True
    assert await link.publish(AXES, BUTTONS) is True
    assert len(proc.stdin.written) == 2
    for raw in proc.stdin.written:
        assert raw.endswith(b"\n") and raw.count(b"\n") == 1
        assert json.loads(raw) == {"axes": AXES, "buttons": BUTTONS}
    await link.close()


async def test_readers_track_the_latest_count():
    link, proc = await make()
    assert link.readers == 0
    proc.say({"ready": True})
    proc.say({"readers": 1})
    await settle()
    assert link.readers == 1
    proc.say({"readers": 0})
    await settle()
    assert link.readers == 0
    await link.close()


async def test_remote_active_only_within_the_window():
    clock = Clock()
    link, proc = await make(clock=clock)
    proc.say({"ready": True})
    assert not link.remote_active()
    proc.say({"foreign": True})
    await settle()
    clock.t = 0.9
    assert link.remote_active()
    clock.t = 1.1
    assert not link.remote_active()
    await link.close()


async def test_a_dead_child_is_unavailable_and_says_why():
    link, proc = await make()
    proc.say({"ready": True})
    await settle()
    assert link.available
    proc.die(3)
    await settle()
    assert not link.available
    assert "exit" in link.unavailable_reason()
    assert "3" in link.unavailable_reason()
    assert await link.publish(AXES, BUTTONS) is False
    assert proc.stdin.written == []
    await link.close()


async def test_returncode_alone_marks_it_unavailable():
    link, proc = await make()
    proc.say({"ready": True})
    await settle()
    proc.returncode = 1  # stdout has not reported EOF yet
    assert not link.available
    assert await link.publish(AXES, BUTTONS) is False
    assert proc.stdin.written == []
    await link.close()


async def test_a_failing_stdin_write_marks_it_unavailable_without_raising():
    link, proc = await make(FakeProcess(stdin_fail=BrokenPipeError("pipe")))
    proc.say({"ready": True})
    await settle()
    assert link.available
    assert await link.publish(AXES, BUTTONS) is False
    assert not link.available
    assert "write" in link.unavailable_reason()
    await link.close()


async def test_garbled_lines_are_skipped():
    link, proc = await make()
    proc.raw(b'{"ready": tr{"readers": 2}\n')
    proc.raw(b"\xff\xfe\n")
    proc.raw(b"[1, 2]\n")
    proc.say({"ready": True})
    proc.say({"readers": 2})
    await settle()
    assert link.available
    assert link.readers == 2
    await link.close()


async def test_unready_reason_before_ready():
    link, proc = await make()
    assert "ready" in link.unavailable_reason()
    await link.close()


async def test_spawn_failure_is_logged_once_and_never_raises(caplog):
    async def spawn():
        raise FileNotFoundError("no python")

    link = JoyLink(spawn)
    with caplog.at_level(logging.WARNING, logger="robot_bridge.joy_link"):
        await link.start()
        await link.start()
    assert not link.available
    assert await link.publish(AXES, BUTTONS) is False
    assert "no python" in link.unavailable_reason()
    assert len([r for r in caplog.records if r.name == "robot_bridge.joy_link"]) == 1
    await link.close()


async def test_close_kills_the_child_and_is_safe_twice():
    link, proc = await make()
    proc.say({"ready": True})
    await settle()
    await link.close()
    await link.close()
    assert proc.killed
    assert not link.available


async def ready_link():
    link, proc = await make()
    proc.say({"ready": True, "readers": 1})
    await settle()
    assert link.available
    return link, proc


async def test_a_backlog_above_the_limit_fails_the_link_without_writing():
    link, proc = await ready_link()
    proc.stdin.transport.buffered = MAX_BACKLOG_BYTES + 1
    assert await link.publish(AXES, BUTTONS) is False
    assert proc.stdin.written == []
    assert not link.available
    assert "not keeping up" in link.unavailable_reason()
    assert proc.killed  # nothing still in the pipe may reach the robot

    # Sticky: the buffer clearing does not bring the pipe back.
    proc.stdin.transport.buffered = 0
    assert await link.publish(AXES, BUTTONS) is False
    assert proc.stdin.written == []


async def test_a_backlog_at_the_limit_still_publishes():
    link, proc = await ready_link()
    proc.stdin.transport.buffered = MAX_BACKLOG_BYTES
    assert await link.publish(AXES, BUTTONS) is True
    assert len(proc.stdin.written) == 1


async def test_a_drain_that_times_out_fails_the_link():
    link, proc = await ready_link()
    proc.stdin.stall = True
    assert await link.publish(AXES, BUTTONS) is False
    assert not link.available
    assert "not keeping up" in link.unavailable_reason()
    assert proc.killed


# --- final review minor 5: the child joins the bridge's DDS domain ------------


async def test_spawn_passes_the_bridges_dds_domain_to_the_child(monkeypatch):
    import joy_link

    calls = []

    async def fake_exec(*args, **kwargs):
        calls.append((args, kwargs))
        return FakeProcess()

    monkeypatch.setattr(joy_link.asyncio, "create_subprocess_exec", fake_exec)
    spawn = joy_link.spawn_joy_publisher("/usr/bin/python3", "/opt/dds", 5)
    await spawn()

    (args, kwargs), = calls
    assert args[0] == "/usr/bin/python3"
    assert args[1].endswith("joy_publisher_process.py")
    assert list(args[2:]) == ["--domain", "5"]
    assert kwargs["env"]["CYCLONEDDS_HOME"] == "/opt/dds"


async def test_fail_is_public_sticky_and_kills_the_child():
    link, proc = await ready_link()
    assert link.fail("joy publish stalled") is False
    assert proc.killed
    assert link.unavailable_reason() == "joy publish stalled"
    assert await link.publish(AXES, BUTTONS) is False


# --- the child's watchdog and start rest report themselves -------------------


async def test_a_watchdog_line_is_counted_and_warned_not_skipped(caplog):
    link, proc = await ready_link()
    assert link.watchdog_trips == 0
    with caplog.at_level(logging.WARNING, logger="robot_bridge.joy_link"):
        proc.say({"watchdog": "rested"})
        proc.say({"watchdog": "rested"})
        await settle()
    assert link.watchdog_trips == 2
    assert link._skipped_lines == 0
    assert link.available
    warnings = [r for r in caplog.records if r.name == "robot_bridge.joy_link"]
    assert len(warnings) == 2 and all(r.levelno == logging.WARNING for r in warnings)
    assert "stalled" in warnings[0].getMessage()
    await link.close()


async def test_a_watchdog_trip_with_the_remote_live_is_not_a_stall(caplog):
    # JoyDriver goes silent on purpose when the remote takes over a drive, so
    # the child's watchdog always fires then and finds the remote: expected,
    # not a bridge stall, and it must not bury the real ones.
    link, proc = await ready_link()
    with caplog.at_level(logging.INFO, logger="robot_bridge.joy_link"):
        proc.say({"watchdog": "remote"})
        await settle()
    assert link.watchdog_trips == 0
    assert link._skipped_lines == 0
    assert link.available
    records = [r for r in caplog.records if r.name == "robot_bridge.joy_link"]
    assert len(records) == 1 and records[0].levelno == logging.INFO
    await link.close()


async def test_a_start_rest_line_is_logged_at_info_and_changes_nothing(caplog):
    link, proc = await ready_link()
    with caplog.at_level(logging.INFO, logger="robot_bridge.joy_link"):
        proc.say({"start_rest": 11})
        await settle()
    assert link.available
    assert link.watchdog_trips == 0
    assert link._skipped_lines == 0
    records = [r for r in caplog.records if r.name == "robot_bridge.joy_link"]
    assert len(records) == 1 and records[0].levelno == logging.INFO
    assert "11" in records[0].getMessage()
    await link.close()
