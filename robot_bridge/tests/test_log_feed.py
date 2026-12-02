"""The robot's log in the console (log_feed.py): parsing the journal's record
shapes, folding, batching, the history cap, requests and their answers, and a
host with no journal. No real journalctl: a fake process stands in."""
import asyncio
import json
import logging
import threading
from datetime import datetime, timedelta, timezone

import pytest

import log_feed
from log_feed import (
    ERROR_BAD_SINCE, ERROR_FEED_OFF, ERROR_NO_JOURNAL, ERROR_TIMEOUT, Line, LiveFolder, LogFeed,
    RecordParser, build_log_feed, chunk, clamp_since, fold, follow_args, history_args, iso_at,
    keep_newest, nav_chatter, parse_since, read_history, systemd_level,
)
from shared.schemas import logs as schema

BRIDGE = "roverhub-bridge.service"
NAV = "roverhub-nav.service"
# 2026-11-13T00:00:00Z
T0 = 1_794_528_000_000_000
KST = timezone(timedelta(hours=9))


def rec(unit, message, t_us=T0, **extra):
    """A journal record as journalctl -o json writes it (fields are strings)."""
    record = {"__CURSOR": extra.pop("cursor", f"c{t_us}"), "__REALTIME_TIMESTAMP": str(t_us),
              "MESSAGE": message, "PRIORITY": extra.pop("priority", "6")}
    if unit is not None:
        record["_SYSTEMD_UNIT"] = unit
    record.update(extra)
    return record


def raw(record) -> bytes:
    return json.dumps(record).encode()


def systemd_rec(about, message, t_us=T0, priority="6"):
    return rec("init.scope", message, t_us, UNIT=about, priority=priority)


def parse_all(records):
    parser = RecordParser()
    return [parser.parse(r) for r in records]


# --- the fake journalctl --------------------------------------------------------


class FakeProc:
    """asyncio.subprocess.Process as the feed uses it. `hang` keeps stdout open
    until kill(), as `journalctl -f` does."""

    def __init__(self, lines=(), returncode=0, stderr=b"", hang=False):
        self.stdout = asyncio.StreamReader(limit=log_feed.STREAM_LIMIT_BYTES)
        self.stderr = asyncio.StreamReader()
        for line in lines:
            self.stdout.feed_data((line if isinstance(line, bytes) else raw(line)) + b"\n")
        self.stderr.feed_data(stderr)
        self._final = returncode
        self._hang = hang
        self.returncode = None
        self.killed = False
        self._exited = asyncio.Event()
        if not hang:
            self.stdout.feed_eof()
            self.stderr.feed_eof()

    def kill(self):
        self.killed = True
        if self._hang:  # one that has exited keeps its own code
            self._final = -9
        self.stdout.feed_eof()
        self.stderr.feed_eof()
        self._exited.set()

    async def wait(self):
        if self._hang:
            await self._exited.wait()
        self.returncode = self._final
        return self._final


class FakeSpawn:
    def __init__(self, *procs, error=None):
        self.procs = list(procs)
        self.calls = []
        self.error = error

    async def __call__(self, args):
        self.calls.append(args)
        if self.error is not None:
            raise self.error
        return self.procs.pop(0)


def make_feed(spawn=None, *, which="/usr/bin/journalctl", enabled=True, now_us=T0, published=None, **kw):
    published = published if published is not None else []
    feed = LogFeed("robot-x", "site-x", published.append, schema, enabled=enabled,
                   spawn=spawn or FakeSpawn(), which=lambda name: which,
                   clock=lambda: now_us / 1_000_000, tz=KST, **kw)
    return feed, published


# --- the contract mirrors --------------------------------------------------------


def test_the_limits_mirror_the_schema():
    assert log_feed.MAX_LOG_MESSAGE_CHARS == schema.MAX_LOG_MESSAGE_CHARS
    assert log_feed.MAX_LOG_BATCH_LINES == schema.MAX_LOG_BATCH_LINES
    assert log_feed.MAX_LOG_HISTORY_HOURS == schema.MAX_LOG_HISTORY_HOURS
    assert log_feed.MAX_LOG_HISTORY_LINES == schema.MAX_LOG_HISTORY_LINES


def test_the_module_does_not_import_the_logs_schema_at_import_time():
    """A device whose shared/ predates 0.0.22 must still import the bridge."""
    import ast
    import inspect

    for module in (log_feed, __import__("connection_manager"), __import__("main")):
        tree = ast.parse(inspect.getsource(module))
        for node in tree.body:  # module level only
            if isinstance(node, ast.ImportFrom):
                assert node.module != "shared.schemas.logs"
                assert not (node.module == "shared.schemas" and any(a.name == "logs" for a in node.names))
            if isinstance(node, ast.Import):
                assert all(a.name != "shared.schemas.logs" for a in node.names)


# --- parsing: bridge ------------------------------------------------------------


@pytest.mark.parametrize("prefix, level", [
    ("INFO", "info"), ("WARNING", "warn"), ("ERROR", "error"), ("CRITICAL", "error"),
])
def test_bridge_lines_take_level_and_logger_from_python_logging_format(prefix, level):
    [line] = parse_all([rec(BRIDGE, f"{prefix}:robot_bridge.nav_goals:nav goal g1 stopped: a: b")])
    assert (line.source, line.level, line.logger) == ("bridge", level, "robot_bridge.nav_goals")
    assert line.message == "nav goal g1 stopped: a: b"
    assert line.at_us == T0


def test_bridge_debug_lines_are_dropped():
    assert parse_all([rec(BRIDGE, "DEBUG:robot_bridge.paho:Sending PUBLISH")]) == [None]


def test_a_traceback_is_an_error_line_by_line():
    lines = parse_all([
        rec(BRIDGE, "ERROR:robot_bridge.main:unhandled error while executing command"),
        rec(BRIDGE, "Traceback (most recent call last):"),
        rec(BRIDGE, '  File "/home/rover/command_sender.py", line 10, in handle'),
        rec(BRIDGE, "ValueError: boom"),
    ])
    assert [line.level for line in lines] == ["error"] * 4
    assert [line.logger for line in lines] == ["robot_bridge.main", None, None, None]


def test_a_traceback_after_an_info_line_is_still_an_error_throughout():
    """An uncaught exception has no logging line before it."""
    lines = parse_all([
        rec(BRIDGE, "INFO:robot_bridge.main:robot_bridge started"),
        rec(BRIDGE, "Traceback (most recent call last):"),
        rec(BRIDGE, '  File "main.py", line 1, in <module>'),
        rec(BRIDGE, "KeyboardInterrupt"),
    ])
    assert [line.level for line in lines] == ["info", "error", "error", "error"]


def test_an_unprefixed_bridge_line_takes_the_level_of_the_line_before():
    lines = parse_all([
        rec(BRIDGE, "WARNING:robot_bridge.cloud_loss:CLOUD LOST"),
        rec(BRIDGE, "some text a library printed"),
        rec(BRIDGE, "INFO:robot_bridge.main:back"),
        rec(BRIDGE, "more printed text"),
    ])
    assert [line.level for line in lines] == ["warn", "warn", "info", "info"]


def test_an_unprefixed_first_line_is_info():
    [line] = parse_all([rec(BRIDGE, "start_bridge: no venv interpreter")])
    assert (line.level, line.logger) == ("info", None)


def test_a_bridge_child_logging_in_ros_format_is_read_as_such():
    [line] = parse_all([rec(BRIDGE, "[WARN] [1794561757.42] [roverhub_nav_relay]: no /scan for 2 s")])
    assert (line.level, line.logger, line.message) == ("warn", "roverhub_nav_relay", "no /scan for 2 s")


# --- parsing: nav ---------------------------------------------------------------


@pytest.mark.parametrize("level_text, level", [
    ("WARN", "warn"), ("ERROR", "error"), ("FATAL", "error"),
])
def test_nav_warnings_and_errors_are_kept_with_the_node_as_logger(level_text, level):
    message = (f"[planner_server-12] [{level_text}] [1794561757.428265211] "
               "[global_costmap.global_costmap]: Timed out waiting for transform from base_link to map")
    [line] = parse_all([rec(NAV, message)])
    assert (line.source, line.level, line.logger) == ("nav", level, "global_costmap.global_costmap")
    assert line.message == "Timed out waiting for transform from base_link to map"


@pytest.mark.parametrize("message", [
    "[planner_server-12] [INFO] [1794561757.4] [global_costmap.global_costmap]: Received request",
    "[planner_server-12] [DEBUG] [1794561757.4] [planner_server]: tick",
    "[component_container-1] plain stdout with no level",
    "nav_service.sh: starting the lidar driver",
    "[INFO] [launch]: All log files can be found below /home/rover/.ros/log",
])
def test_nav_info_debug_and_unbracketed_lines_are_not_sent(message):
    assert parse_all([rec(NAV, message)]) == [None]


def test_launch_lines_without_a_process_prefix_are_read():
    [line] = parse_all([rec(NAV, "[ERROR] [amcl-3]: process has died [pid 4242, exit code -6]")])
    assert (line.level, line.logger, line.message) == ("error", "amcl-3", "process has died [pid 4242, exit code -6]")


def test_ansi_colour_is_stripped():
    [line] = parse_all([rec(NAV, "\x1b[33m[amcl-3] [WARN] [1.5] [amcl]: AMCL cannot publish a pose\x1b[0m")])
    assert (line.level, line.message) == ("warn", "AMCL cannot publish a pose")


def test_a_message_journalctl_wrote_as_bytes_is_decoded():
    record = rec(BRIDGE, None)
    record["MESSAGE"] = list("ERROR:robot_bridge.x:café \x07".encode())
    [line] = parse_all([record])
    assert (line.level, line.message) == ("error", "café \x07")


# --- parsing: systemd's lines about the units -------------------------------------


@pytest.mark.parametrize("message, level", [
    ("Started RoverHub edge bridge (robot gRPC/DDS <-> cloud MQTT).", "info"),
    ("Stopping RoverHub edge bridge (robot gRPC/DDS <-> cloud MQTT)...", "info"),
    ("roverhub-bridge.service: Main process exited, code=exited, status=1/FAILURE", "warn"),
    ("roverhub-bridge.service: Main process exited, code=killed, status=2/INT", "info"),
    ("roverhub-bridge.service: Main process exited, code=killed, status=6/ABRT", "warn"),
    ("roverhub-bridge.service: Failed with result 'exit-code'.", "error"),
    ("roverhub-bridge.service: Watchdog timeout (limit 30s)!", "error"),
    ("roverhub-bridge.service: Scheduled restart job, restart counter is at 3.", "warn"),
])
def test_systemd_lines_about_the_bridge_are_kept_at_the_level_they_imply(message, level):
    [line] = parse_all([systemd_rec(BRIDGE, message)])
    assert (line.source, line.logger, line.level) == ("bridge", "systemd", level)
    assert line.message == message


def test_systemd_lines_about_nav_are_kept_even_at_info():
    [line] = parse_all([systemd_rec(NAV, "Started RoverHub Nav2 stack.")])
    assert (line.source, line.logger, line.level) == ("nav", "systemd", "info")


def test_a_core_dump_of_a_unit_is_an_error():
    record = rec("systemd-coredump@0-1-0.service", "Process 4242 (python3) of user 1000 dumped core.",
                 COREDUMP_UNIT=BRIDGE)
    [line] = parse_all([record])
    assert (line.source, line.logger, line.level) == ("bridge", "systemd", "error")


def test_lines_about_other_units_are_dropped():
    assert parse_all([systemd_rec("ssh.service", "Started OpenBSD Secure Shell server."),
                      rec("cron.service", "INFO:x:y")]) == [None, None]


def test_systemd_priority_decides_an_unrecognised_line():
    assert systemd_level("something odd", 3) == "error"
    assert systemd_level("something odd", 4) == "warn"
    assert systemd_level("something odd", 6) == "info"


def test_a_long_message_is_cut_to_the_limit():
    [line] = parse_all([rec(BRIDGE, "ERROR:robot_bridge.x:" + "x" * 5000)])
    assert len(line.message) == schema.MAX_LOG_MESSAGE_CHARS
    assert line.message.endswith("…")
    schema.LogLine(at="2026-11-13T00:00:00.000+00:00", source="bridge", level="error", message=line.message)


def test_records_with_no_time_or_no_message_are_dropped():
    no_time = rec(BRIDGE, "INFO:x:y")
    del no_time["__REALTIME_TIMESTAMP"]
    no_message = rec(BRIDGE, "INFO:x:y")
    del no_message["MESSAGE"]
    assert parse_all([no_time, no_message]) == [None, None]


def test_nav_chatter_is_recognised_without_parsing_but_nothing_else_is():
    info = "[planner_server-12] [INFO] [1.0] [global_costmap.global_costmap]: Received request"
    assert nav_chatter(raw(rec(NAV, info)))
    assert not nav_chatter(raw(rec(NAV, info.replace("[INFO]", "[WARN]"))))
    assert not nav_chatter(raw(rec(BRIDGE, info)))  # a bridge child's ROS info line is the bridge's


# --- folding ----------------------------------------------------------------------


def _line(source, message, t_us, level="warn"):
    return Line(at_us=t_us, source=source, level=level, logger="amcl", message=message)


def test_the_5056_repeat_case_folds_to_one_line_per_source():
    """Six hours on rover-jetson, 2026-11-13: 5,056 of 5,104 nav warnings were
    one line, with the bridge's own lines in between."""
    amcl = "AMCL cannot publish a pose or update the transform. Please set the initial pose..."
    lines = []
    t = T0
    for i in range(5056):
        lines.append(_line("nav", amcl, t))
        t += 4_000_000
        if i in (100, 3000):
            lines.append(_line("bridge", f"bridge line {i}", t, level="info"))
            t += 1
    folded = fold(lines)
    assert [line.source for line in folded] == ["nav", "bridge", "bridge"]
    nav = folded[0]
    assert nav.repeat == 5056
    assert nav.at_us == T0 and nav.last_us == T0 + 5055 * 4_000_000 + 2


def test_a_different_line_between_repeats_breaks_the_fold():
    lines = [_line("nav", "a", T0), _line("nav", "a", T0 + 1), _line("nav", "b", T0 + 2), _line("nav", "a", T0 + 3)]
    assert [(line.message, line.repeat) for line in fold(lines)] == [("a", 2), ("b", 1), ("a", 1)]


def test_the_same_message_at_another_level_is_another_line():
    lines = [_line("nav", "a", T0, "warn"), _line("nav", "a", T0 + 1, "error")]
    assert [line.repeat for line in fold(lines)] == [1, 1]


def test_live_folding_sends_a_line_at_once_and_its_repeats_later_with_their_count():
    folder = LiveFolder(flush_after_s=30.0)
    first = folder.push(_line("nav", "a", T0), T0)
    assert [(line.message, line.repeat) for line in first] == [("a", 1)]
    assert folder.push(_line("nav", "a", T0 + 1_000_000), T0 + 1_000_000) == []
    assert folder.push(_line("nav", "a", T0 + 2_000_000), T0 + 2_000_000) == []
    out = folder.push(_line("nav", "b", T0 + 3_000_000), T0 + 3_000_000)
    assert [(line.message, line.repeat, line.at_us, line.last_us) for line in out] == [
        ("a", 2, T0 + 1_000_000, T0 + 2_000_000), ("b", 1, T0 + 3_000_000, None)]


def test_live_folding_flushes_a_long_repeat_every_30_s():
    folder = LiveFolder(flush_after_s=30.0)
    folder.push(_line("nav", "a", T0), T0)
    for s in range(1, 30):
        assert folder.push(_line("nav", "a", T0 + s * 1_000_000), T0 + s * 1_000_000) == []
    assert folder.tick(T0 + 29_000_000) == []
    [flushed] = folder.tick(T0 + 31_000_000)
    assert flushed.repeat == 29 and flushed.at_us == T0 + 1_000_000 and flushed.last_us == T0 + 29_000_000
    assert folder.tick(T0 + 90_000_000) == []  # nothing held now
    # Still the same line: further repeats are held again, not sent at once.
    assert folder.push(_line("nav", "a", T0 + 91_000_000), T0 + 91_000_000) == []


# --- limits and times ---------------------------------------------------------------


def test_lines_are_batched_at_200():
    assert [len(part) for part in chunk(list(range(450)))] == [200, 200, 50]
    assert chunk([]) == []


def test_the_history_cap_keeps_the_newest_and_says_so():
    lines = [_line("bridge", str(i), T0 + i) for i in range(5003)]
    kept, truncated = keep_newest(lines)
    assert truncated is True and len(kept) == 5000 and kept[0].message == "3"
    kept, truncated = keep_newest(lines[:5000])
    assert truncated is False and len(kept) == 5000


def test_since_is_clamped_to_24_hours():
    now = datetime(2026, 11, 13, 12, 0, tzinfo=timezone.utc)
    assert clamp_since(now - timedelta(hours=48), now) == now - timedelta(hours=24)
    assert clamp_since(now - timedelta(hours=1), now) == now - timedelta(hours=1)


@pytest.mark.parametrize("text, expected", [
    ("2026-11-13T03:00:00Z", datetime(2026, 11, 13, 3, tzinfo=timezone.utc)),
    ("2026-11-13T12:00:00+09:00", datetime(2026, 11, 13, 3, tzinfo=timezone.utc)),
    ("2026-11-13T03:00:00", datetime(2026, 11, 13, 3, tzinfo=timezone.utc)),  # no offset: UTC
    ("yesterday", None),
])
def test_since_parsing(text, expected):
    assert parse_since(text) == expected


def test_times_are_iso_with_milliseconds_and_the_offset():
    assert iso_at(T0 + 123_456, KST) == "2026-11-13T09:00:00.123+09:00"
    assert iso_at(T0, timezone.utc) == "2026-11-13T00:00:00.000+00:00"


def test_journalctl_arguments():
    assert history_args(T0 + 999_999, ["nav"]) == [
        "journalctl", "-o", "json", f"--output-fields={log_feed.OUTPUT_FIELDS}", "--no-pager",
        f"--since=@{T0 // 1_000_000}", "--until=now", "-u", NAV]
    follow = follow_args(None)
    assert "-f" in follow and ["-n", "0"] == follow[follow.index("-n"):follow.index("-n") + 2]
    assert follow[-4:] == ["-u", BRIDGE, "-u", NAV]
    assert "--after-cursor=s=abc" in follow_args("s=abc") and "-n" not in follow_args("s=abc")


# --- history reads ----------------------------------------------------------------


async def test_a_history_read_parses_folds_and_filters():
    amcl = "[amcl-3] [WARN] [1.0] [amcl]: AMCL cannot publish a pose"
    records = [
        rec(BRIDGE, "INFO:robot_bridge.main:early", T0 - 10),  # before since: dropped
        rec(NAV, amcl, T0 + 1),
        rec(BRIDGE, "INFO:robot_bridge.main:started", T0 + 2),
        rec(NAV, "[planner_server-12] [INFO] [1.0] [planner_server]: chatter", T0 + 3),
        rec(NAV, amcl, T0 + 4),
        rec(NAV, amcl, T0 + 5),
        b"-- No entries --",
        b"{not json",
    ]
    spawn = FakeSpawn(FakeProc(records))
    lines, truncated, error = await read_history(spawn, T0, ["bridge", "nav"])
    assert error is None and truncated is False
    assert [(line.source, line.message, line.repeat) for line in lines] == [
        ("nav", "AMCL cannot publish a pose", 3), ("bridge", "started", 1)]
    assert lines[0].last_us == T0 + 5


async def test_a_history_read_over_the_cap_keeps_the_newest_5000():
    records = [rec(BRIDGE, f"INFO:robot_bridge.x:line {i}", T0 + i) for i in range(5003)]
    lines, truncated, error = await read_history(FakeSpawn(FakeProc(records)), T0, ["bridge"])
    assert error is None and truncated is True
    assert len(lines) == 5000 and lines[0].message == "line 3" and lines[-1].message == "line 5002"


async def test_a_history_read_for_bridge_only_leaves_nav_out():
    records = [rec(NAV, "[amcl-3] [ERROR] [1.0] [amcl]: x", T0), rec(BRIDGE, "WARNING:robot_bridge.x:y", T0 + 1)]
    spawn = FakeSpawn(FakeProc(records))
    lines, _, _ = await read_history(spawn, T0, ["bridge"])
    assert [line.source for line in lines] == ["bridge"]
    assert spawn.calls[0][-2:] == ["-u", BRIDGE]


async def test_a_journal_that_fails_is_an_error_not_an_empty_log():
    proc = FakeProc([], returncode=1, stderr=b"Failed to open journal: Permission denied\nmore\n")
    lines, truncated, error = await read_history(FakeSpawn(proc), T0, ["bridge"])
    assert lines == [] and truncated is False
    assert error == "The robot's journal could not be read: Failed to open journal: Permission denied"


async def test_a_missing_journalctl_at_spawn_is_the_no_journal_error():
    lines, _, error = await read_history(FakeSpawn(error=FileNotFoundError("journalctl")), T0, ["bridge"])
    assert lines == [] and error == ERROR_NO_JOURNAL


async def test_a_history_read_that_hangs_is_stopped_and_says_so():
    proc = FakeProc([rec(BRIDGE, "INFO:x:y")], hang=True)
    lines, _, error = await read_history(FakeSpawn(proc), T0, ["bridge"], timeout_s=0.05)
    assert lines == [] and error == ERROR_TIMEOUT
    assert proc.killed


# --- requests and answers -------------------------------------------------------


def _request(**over):
    return schema.LogRequest(**{"request_id": "req-1", "since": "2026-11-12T23:00:00Z",
                                "sources": ["bridge", "nav"], **over})


async def test_a_request_is_answered_in_batches_the_last_done():
    records = [rec(BRIDGE, f"INFO:robot_bridge.x:line {i}", T0 - 3_000_000_000 + i) for i in range(450)]
    feed, published = make_feed(FakeSpawn(FakeProc(records)))
    await feed.answer(_request())
    assert [len(b.lines) for b in published] == [200, 200, 50]
    assert [b.done for b in published] == [False, False, True]
    assert {b.request_id for b in published} == {"req-1"}
    assert all(b.robot_id == "robot-x" and b.site_id == "site-x" and b.error is None for b in published)
    for batch in published:
        schema.LogBatch.model_validate_json(batch.model_dump_json())
    first = published[0].lines[0]
    assert first.at == iso_at(T0 - 3_000_000_000, KST) and first.at.endswith("+09:00")


async def test_an_empty_answer_is_one_done_batch():
    feed, published = make_feed(FakeSpawn(FakeProc([])))
    await feed.answer(_request())
    assert len(published) == 1
    assert published[0].lines == [] and published[0].done is True and published[0].error is None


async def test_a_truncated_answer_says_so():
    records = [rec(BRIDGE, f"INFO:robot_bridge.x:{i}", T0 - 5_100_000_000 + i) for i in range(5001)]
    feed, published = make_feed(FakeSpawn(FakeProc(records)))
    await feed.answer(_request(since="2026-11-12T22:00:00Z"))
    assert sum(len(b.lines) for b in published) == 5000
    assert all(b.truncated for b in published) and published[-1].done


async def test_a_request_further_back_than_24_h_is_clamped():
    spawn = FakeSpawn(FakeProc([]))
    feed, _ = make_feed(spawn)
    await feed.answer(_request(since="2026-11-10T00:00:00Z"))
    assert f"--since=@{T0 // 1_000_000 - 24 * 3600}" in spawn.calls[0]


async def test_a_journal_failure_is_one_done_batch_with_the_error():
    feed, published = make_feed(FakeSpawn(FakeProc([], returncode=1, stderr=b"No journal files were found.")))
    await feed.answer(_request())
    assert len(published) == 1
    assert published[0].done and published[0].lines == []
    assert published[0].error == "The robot's journal could not be read: No journal files were found."


async def test_an_unreadable_since_is_answered_with_an_error():
    spawn = FakeSpawn()
    feed, published = make_feed(spawn)
    await feed.answer(_request(since="last tuesday"))
    assert published[0].error == ERROR_BAD_SINCE and published[0].done
    assert spawn.calls == []


async def test_with_the_feed_off_a_request_is_answered_saying_so():
    spawn = FakeSpawn()
    feed, published = make_feed(spawn, enabled=False)
    await feed.answer(_request())
    assert published[0].error == ERROR_FEED_OFF and published[0].done
    assert spawn.calls == [] and feed.live is False


async def test_a_request_from_paho_thread_is_answered_on_the_loop():
    feed, published = make_feed(FakeSpawn(FakeProc([rec(BRIDGE, "WARNING:robot_bridge.x:hello", T0 - 1)])))
    feed.bind_loop(asyncio.get_running_loop())
    payload = _request().model_dump_json().encode()
    thread = threading.Thread(target=feed.on_request_bytes, args=(payload,))
    thread.start()
    thread.join()
    for _ in range(100):
        if published:
            break
        await asyncio.sleep(0.01)
    assert [(b.request_id, b.done, [line.message for line in b.lines]) for b in published] == [
        ("req-1", True, ["hello"])]


@pytest.mark.parametrize("payload", [
    b"{not json",
    b'{"since": "2026-11-13T00:00:00Z"}',  # no request_id
    b'{"request_id": "", "since": "2026-11-13T00:00:00Z"}',
    b'{"request_id": "r", "since": "2026-11-13T00:00:00Z", "sources": []}',
    b'{"request_id": "r", "since": "2026-11-13T00:00:00Z", "sources": ["kernel"]}',
])
async def test_a_malformed_request_is_logged_and_not_answered(payload, caplog):
    spawn = FakeSpawn()
    feed, published = make_feed(spawn)
    feed.bind_loop(asyncio.get_running_loop())
    with caplog.at_level(logging.DEBUG, logger="robot_bridge.log_feed"):
        feed.on_request_bytes(payload)  # never raises
    await asyncio.sleep(0)
    assert published == [] and spawn.calls == []
    assert [r.levelno for r in caplog.records] == [logging.WARNING]


# --- a host with no journal -----------------------------------------------------


async def test_no_journalctl_turns_the_live_feed_off_with_one_warning(caplog):
    spawn = FakeSpawn()
    with caplog.at_level(logging.DEBUG, logger="robot_bridge.log_feed"):
        feed, published = make_feed(spawn, which=None)
        assert feed.live is False
        await asyncio.wait_for(feed.run(asyncio.Event()), timeout=1.0)  # returns at once
        await feed.answer(_request())
    warnings = [r for r in caplog.records if r.levelno >= logging.WARNING]
    assert len(warnings) == 1 and "journalctl not found" in warnings[0].getMessage()
    assert spawn.calls == []
    assert published[0].error == ERROR_NO_JOURNAL and published[0].done


def test_a_shared_older_than_0_0_22_runs_without_the_feed(make_config, monkeypatch, caplog):
    monkeypatch.setattr(log_feed, "load_log_schema", lambda: None)
    with caplog.at_level(logging.WARNING, logger="robot_bridge.log_feed"):
        assert build_log_feed(make_config(), lambda batch: None) is None
    assert "older than schema 0.0.22" in caplog.text


def test_build_log_feed_follows_the_config(make_config):
    feed = build_log_feed(make_config(log_feed_enabled=False), lambda batch: None,
                          which=lambda name: "/usr/bin/journalctl")
    assert feed is not None and feed.live is False
    feed = build_log_feed(make_config(), lambda batch: None, which=lambda name: "/usr/bin/journalctl")
    assert feed.live is True


# --- the live stream --------------------------------------------------------------


def test_live_lines_go_out_as_one_batch_per_flush():
    feed, published = make_feed()
    feed.ingest(raw(rec(BRIDGE, "WARNING:robot_bridge.cloud_loss:CLOUD LOST", T0)))
    feed.ingest(raw(rec(NAV, "[amcl-3] [INFO] [1.0] [amcl]: chatter", T0 + 1)))
    feed.ingest(raw(rec(NAV, "[amcl-3] [ERROR] [1.0] [amcl]: lost", T0 + 2)))
    feed.ingest(b"garbage")
    feed.flush_live()
    [batch] = published
    assert batch.request_id is None and batch.done is False and batch.truncated is False
    assert [(line.source, line.level, line.message) for line in batch.lines] == [
        ("bridge", "warn", "CLOUD LOST"), ("nav", "error", "lost")]
    feed.flush_live()
    assert len(published) == 1  # nothing new: nothing sent


def test_live_repeats_are_sent_with_their_count_when_due():
    now = [T0]
    published = []
    feed = LogFeed("robot-x", "site-x", published.append, schema, spawn=FakeSpawn(),
                   which=lambda name: "/usr/bin/journalctl", clock=lambda: now[0] / 1_000_000, tz=KST)
    amcl = "[amcl-3] [WARN] [1.0] [amcl]: AMCL cannot publish a pose"
    for s in range(10):
        now[0] = T0 + s * 2_000_000
        feed.ingest(raw(rec(NAV, amcl, now[0])))
        feed.flush_live()
    assert [len(b.lines) for b in published] == [1]  # the first at once, the rest held
    now[0] = T0 + 40_000_000
    feed.flush_live()
    [line] = published[-1].lines
    assert line.repeat == 9 and line.at == iso_at(T0 + 2_000_000, KST)
    assert line.last_at == iso_at(T0 + 18_000_000, KST)


def test_a_flood_of_live_lines_is_capped_and_says_so():
    feed, published = make_feed()
    for i in range(1500):
        feed.ingest(raw(rec(BRIDGE, f"INFO:robot_bridge.x:{i}", T0 + i)))
    feed.flush_live()
    lines = [line for b in published for line in b.lines]
    assert len(lines) == log_feed.MAX_LIVE_LINES_PER_INTERVAL
    assert lines[0].message.startswith("501 log lines were not sent") and lines[-1].message == "1499"
    assert all(len(b.lines) <= 200 for b in published)


async def test_the_follower_restarts_from_its_cursor_and_is_killed_on_close():
    first = FakeProc([rec(BRIDGE, "ERROR:robot_bridge.x:one", T0, cursor="c1"),
                      rec(NAV, "[amcl-3] [WARN] [1.0] [amcl]: two", T0 + 1, cursor="c2")], returncode=1)
    second = FakeProc([], hang=True)
    spawn = FakeSpawn(first, second)
    sleeps = []

    async def sleep(s):
        sleeps.append(s)
        await asyncio.sleep(0)

    feed, published = make_feed(spawn, sleep=sleep, monotonic=lambda: 0.0)
    stop = asyncio.Event()
    task = asyncio.ensure_future(feed.run(stop))
    for _ in range(200):
        if len(spawn.calls) == 2:
            break
        await asyncio.sleep(0)
    assert spawn.calls[0][spawn.calls[0].index("-n"):][:2] == ["-n", "0"]
    assert "--after-cursor=c2" in spawn.calls[1]
    assert log_feed.FOLLOW_BACKOFF_MIN_S in sleeps
    stop.set()
    await feed.close()
    await asyncio.wait_for(task, timeout=1.0)
    assert second.killed
    messages = [line.message for b in published for line in b.lines]
    assert messages == ["one", "two"]


async def test_a_cursor_journalctl_cannot_seek_to_is_dropped():
    first = FakeProc([rec(BRIDGE, "ERROR:robot_bridge.x:one", T0, cursor="c1")], returncode=1)
    refused = FakeProc([], returncode=1, stderr=b"Failed to seek to cursor: Invalid argument")
    spawn = FakeSpawn(first, refused, FakeProc([], hang=True))

    async def sleep(s):
        await asyncio.sleep(0)

    feed, _ = make_feed(spawn, sleep=sleep, monotonic=lambda: 0.0)
    stop = asyncio.Event()
    task = asyncio.ensure_future(feed.run(stop))
    for _ in range(300):
        if len(spawn.calls) == 3:
            break
        await asyncio.sleep(0)
    stop.set()
    await feed.close()
    await asyncio.wait_for(task, timeout=1.0)
    assert "--after-cursor=c1" in spawn.calls[1]
    assert "-n" in spawn.calls[2] and not any(a.startswith("--after-cursor") for a in spawn.calls[2])


async def test_the_follower_backs_off_while_journalctl_keeps_failing(caplog):
    spawn = FakeSpawn(*[FakeProc([], returncode=1) for _ in range(5)], FakeProc([], hang=True))
    follow_sleeps = []

    async def sleep(s):
        if s != 0.5:  # the publisher's own interval
            follow_sleeps.append(s)
        await asyncio.sleep(0)

    feed, _ = make_feed(spawn, sleep=sleep, monotonic=lambda: 0.0, batch_interval_s=0.5)
    stop = asyncio.Event()
    task = asyncio.ensure_future(feed.run(stop))
    for _ in range(500):
        if len(spawn.calls) == 6:
            break
        await asyncio.sleep(0)
    stop.set()
    await feed.close()
    await asyncio.wait_for(task, timeout=1.0)
    assert follow_sleeps == [1.0, 2.0, 4.0, 8.0, 16.0]
    # Warned once, then quiet: a dying follower must not flood the journal it reads.
    warnings = [r for r in caplog.records if r.levelno >= logging.WARNING]
    assert len(warnings) == 1 and "exit code 1" in warnings[0].getMessage()


# --- it never feeds itself --------------------------------------------------------


async def test_nothing_the_feed_does_in_operation_logs_at_info(caplog):
    """Its own lines come back through the journal it reads: anything at info
    or above per batch or per request would publish itself, forever."""
    records = [rec(BRIDGE, f"INFO:robot_bridge.x:line {i}", T0 - 1_000_000 + i) for i in range(300)]
    feed, published = make_feed(FakeSpawn(FakeProc(records), FakeProc([], returncode=1, stderr=b"broken")))
    feed.bind_loop(asyncio.get_running_loop())
    with caplog.at_level(logging.DEBUG):
        await feed.answer(_request())
        await feed.answer(_request(request_id="req-2"))
        feed.on_request_bytes(_request(request_id="req-3", since="nonsense").model_dump_json().encode())
        for i in range(50):
            feed.ingest(raw(rec(BRIDGE, f"WARNING:robot_bridge.x:{i}", T0 + i)))
            feed.flush_live()
        await asyncio.sleep(0.05)
    assert published  # it did work
    assert [r.getMessage() for r in caplog.records if r.levelno >= logging.INFO] == []


# --- config -----------------------------------------------------------------------


def test_log_feed_enabled_defaults_on_and_only_false_turns_it_off(monkeypatch):
    from config import BridgeConfig

    monkeypatch.delenv("LOG_FEED_ENABLED", raising=False)
    assert BridgeConfig.from_env().log_feed_enabled is True
    for value, expected in (("false", False), ("OFF", False), ("0", False), ("true", True), ("yes", True)):
        monkeypatch.setenv("LOG_FEED_ENABLED", value)
        assert BridgeConfig.from_env().log_feed_enabled is expected


def test_log_feed_enabled_must_be_a_bool(make_config):
    with pytest.raises(ValueError, match="LOG_FEED_ENABLED"):
        make_config(log_feed_enabled="yes")


# --- wiring -----------------------------------------------------------------------


def test_main_wires_the_feed_with_the_other_features():
    import inspect

    import main

    source = inspect.getsource(main.run)
    assert "log_feed = build_log_feed(config, connection.publish_logs,\n" in source
    # journald stamps with the system clock, which can be 1970 on a host with no RTC
    assert "offset=lambda: CLOCK.offset_s or 0.0" in source
    assert "connection.subscribe_log_requests(log_feed.on_request_bytes)" in source
    assert "log_feed.bind_loop(loop)" in source
    assert "*([log_feed.run(drive_stop)] if log_feed is not None else [])" in source
    assert "await log_feed.close()" in source


# --- a real subprocess in journalctl's place -------------------------------------


def _python_spawn(script):
    """spawn_journalctl, with this interpreter running `script` in place of
    journalctl: the real asyncio subprocess path, pipes, exit codes and kill."""
    import sys

    from log_feed import spawn_journalctl

    calls = []

    async def spawn(args):
        calls.append(args)
        return await spawn_journalctl([sys.executable, "-c", script])

    spawn.calls = calls
    return spawn


async def test_a_real_subprocess_history_read():
    lines_json = [json.dumps(rec(BRIDGE, f"WARNING:robot_bridge.x:real {i}", T0 + i)) for i in range(3)]
    script = "import sys\n" + "".join(f"print({line!r})\n" for line in lines_json) + \
        "print('a hint', file=sys.stderr)\n"
    lines, truncated, error = await read_history(_python_spawn(script), T0, ["bridge"])
    assert error is None and [line.message for line in lines] == ["real 0", "real 1", "real 2"]


async def test_a_real_subprocess_failure_is_the_error():
    script = "import sys\nprint('Failed to open journal', file=sys.stderr)\nsys.exit(1)\n"
    lines, _, error = await read_history(_python_spawn(script), T0, ["bridge"])
    assert lines == [] and error == "The robot's journal could not be read: Failed to open journal"


async def test_a_real_follower_is_read_live_and_killed_on_close():
    line = json.dumps(rec(BRIDGE, "ERROR:robot_bridge.x:live", T0, cursor="c9"))
    script = f"import sys, time\nprint({line!r}, flush=True)\ntime.sleep(60)\n"
    published = []
    feed = LogFeed("robot-x", "site-x", published.append, schema, spawn=_python_spawn(script),
                   which=lambda name: "journalctl", clock=lambda: T0 / 1_000_000, tz=KST,
                   batch_interval_s=0.02)
    stop = asyncio.Event()
    task = asyncio.ensure_future(feed.run(stop))
    for _ in range(500):
        if published:
            break
        await asyncio.sleep(0.01)
    proc = feed._follower
    stop.set()
    await feed.close()
    await asyncio.wait_for(task, timeout=5.0)
    assert [line.message for b in published for line in b.lines] == ["live"]
    assert proc is not None and proc.returncode is not None  # killed, not left behind


# --- a host whose system clock is not the real time (2026-12-02, Douzone booth) --
#
# The Jetson has no RTC and boots at 1970; the bridge anchors its own clock to the
# backend (clock.py) but leaves the system clock alone, so journald stamps lines in
# 1970. The console asks "since" in real time. Without the offset, journalctl
# refused (--since after --until=now) and every log request failed.

OFF_S = 1_796_190_867   # real time minus the booth Jetson's system time
OFF_US = OFF_S * 1_000_000


def make_skewed_feed(spawn=None, published=None):
    published = published if published is not None else []
    feed = LogFeed("robot-x", "site-x", published.append, schema, spawn=spawn or FakeSpawn(),
                   which=lambda name: "/usr/bin/journalctl",
                   clock=lambda: (T0 - OFF_US) / 1_000_000, tz=KST, offset=lambda: float(OFF_S))
    return feed, published


async def test_a_request_is_asked_of_journalctl_in_the_hosts_own_clock():
    spawn = FakeSpawn(FakeProc([]))
    feed, published = make_skewed_feed(spawn)
    await feed.answer(_request(since="2026-11-12T23:00:00Z"))   # 1 h before T0, real time
    assert f"--since=@{(T0 - OFF_US) // 1_000_000 - 3600}" in spawn.calls[0]
    assert published[-1].error is None


async def test_answered_lines_carry_real_time_not_the_hosts():
    stamp = T0 - OFF_US - 600_000_000          # 10 min ago on the host's clock
    spawn = FakeSpawn(FakeProc([rec(BRIDGE, "INFO:robot_bridge.x:hello", stamp)]))
    feed, published = make_skewed_feed(spawn)
    await feed.answer(_request())
    [line] = [line for b in published for line in b.lines]
    assert line.at == iso_at(T0 - 600_000_000, KST)


async def test_a_skewed_request_is_still_clamped_to_24_h():
    spawn = FakeSpawn(FakeProc([]))
    feed, _ = make_skewed_feed(spawn)
    await feed.answer(_request(since="2026-11-10T00:00:00Z"))
    assert f"--since=@{(T0 - OFF_US) // 1_000_000 - 24 * 3600}" in spawn.calls[0]


def test_live_lines_carry_real_time_not_the_hosts():
    feed, published = make_skewed_feed()
    feed.ingest(raw(rec(BRIDGE, "WARNING:robot_bridge.x:live", T0 - OFF_US)))
    feed.flush_live()
    [line] = [line for b in published for line in b.lines]
    assert line.at == iso_at(T0, KST)
