"""NavLink: the bridge's handle on the Nav2 relay child.

Against a fake process, as test_joy_link does. Every line NavLink writes is
also fed through the child's own parser (nav_relay_process.parse_command_line),
so the two halves of the protocol cannot drift apart unnoticed.
"""
import asyncio
import json
import logging
import math

import pytest

import nav_link
from nav_link import CmdVel, LocalisationCheck, NavLink, NavLinkError, PlacedPose, PoseSample, ScanReport
from nav_relay_process import initial_pose_result_line, locate_result_line, parse_command_line, scan_report


class FakeStdin:
    def __init__(self, log, fail=None):
        self.written: list[bytes] = []
        self.fail = fail
        self.stall = False
        self.closed = False
        self._log = log

    def write(self, data):
        if self.fail:
            raise self.fail
        self.written.append(data)
        self._log.append(("write", json.loads(data)))

    async def drain(self):
        if self.fail:
            raise self.fail
        if self.stall:
            await asyncio.Event().wait()

    def close(self):
        self.closed = True
        self._log.append(("close_stdin",))


class FakeStdout:
    def __init__(self):
        self.queue: asyncio.Queue = asyncio.Queue()

    async def readline(self):
        return await self.queue.get()


class FakeProcess:
    """`exits_on_eof`: the real child exits once its stdin closes."""

    def __init__(self, stdin_fail=None, exits_on_eof=True, ignores_terminate=False):
        self.log: list = []
        self.stdin = FakeStdin(self.log, stdin_fail)
        self.stdout = FakeStdout()
        self.returncode = None
        self.exits_on_eof = exits_on_eof
        self.ignores_terminate = ignores_terminate
        self._exited = asyncio.Event()
        orig_close = self.stdin.close

        def close():
            orig_close()
            if self.exits_on_eof:
                self.die(0)

        self.stdin.close = close

    def say(self, obj):
        self.stdout.queue.put_nowait((json.dumps(obj) + "\n").encode())

    def raw(self, line: bytes):
        self.stdout.queue.put_nowait(line)

    def die(self, code=1):
        if self.returncode is None:
            self.returncode = code
            self._exited.set()
            self.stdout.queue.put_nowait(b"")  # EOF

    async def wait(self):
        await self._exited.wait()
        return self.returncode

    def terminate(self):
        self.log.append(("terminate",))
        if not self.ignores_terminate:
            self.die(-15)

    def kill(self):
        self.log.append(("kill",))
        self.die(-9)

    def sent(self):
        return [entry[1] for entry in self.log if entry[0] == "write"]


class Clock:
    def __init__(self, t=0.0):
        self.t = t

    def __call__(self):
        return self.t


async def settle():
    for _ in range(5):
        await asyncio.sleep(0)


async def make(proc=None, clock=None, ready_timeout_s=1.0, ready=True):
    proc = proc or FakeProcess()

    async def spawn():
        return proc

    if ready:
        proc.say({"ready": True})
    link = NavLink(spawn, clock=clock or Clock(), ready_timeout_s=ready_timeout_s)
    await link.start()
    return link, proc


# --- start ---------------------------------------------------------------------


async def test_start_waits_for_ready():
    proc = FakeProcess()

    async def spawn():
        return proc

    link = NavLink(spawn, ready_timeout_s=2.0)
    starting = asyncio.create_task(link.start())
    await settle()
    assert not starting.done()
    assert not link.available
    assert "ready" in link.unavailable_reason()
    proc.say({"ready": True})
    await asyncio.wait_for(starting, timeout=1.0)
    assert link.available
    await link.close()


async def test_start_times_out_without_ready_and_kills_the_child():
    link, proc = await make(ready_timeout_s=0.05, ready=False)
    assert not link.available
    assert "not ready within" in link.unavailable_reason()
    assert ("kill",) in proc.log
    await link.close()


async def test_a_child_that_dies_before_ready_ends_start_at_once():
    proc = FakeProcess()
    proc.die(2)
    link, _ = await make(proc, ready_timeout_s=30.0, ready=False)  # does not wait 30 s
    assert not link.available
    assert "exited (code 2)" in link.unavailable_reason()
    await link.close()


async def test_spawn_failure_is_unavailable_and_never_raises(caplog):
    async def spawn():
        raise FileNotFoundError("no python")

    link = NavLink(spawn)
    with caplog.at_level(logging.WARNING, logger="robot_bridge.nav_link"):
        await link.start()
        await link.start()
    assert not link.available
    assert "no python" in link.unavailable_reason()
    assert len([r for r in caplog.records if r.name == "robot_bridge.nav_link"]) == 1
    await link.close()


async def test_a_dead_child_is_unavailable_and_says_why():
    link, proc = await make()
    assert link.available
    proc.die(3)
    await settle()
    assert not link.available
    assert "exited (code 3)" in link.unavailable_reason()
    await link.close()


async def test_returncode_alone_marks_it_unavailable():
    link, proc = await make()
    proc.returncode = 1  # stdout has not reported EOF yet
    assert not link.available
    await link.close()


# --- what the child reports ------------------------------------------------------


async def test_cmd_vel_lines_land_in_last_cmd_vel_stamped_on_receipt():
    clock = Clock(42.0)
    link, proc = await make(clock=clock)
    assert link.last_cmd_vel is None
    proc.say({"cmd_vel": {"vx": 0.3, "vy": -0.1, "wz": 0.2, "t": 9999.0}})
    await settle()
    assert link.last_cmd_vel == CmdVel(vx=0.3, vy=-0.1, wz=0.2, captured_at=42.0)
    clock.t = 43.0
    proc.say({"cmd_vel": {"vx": 0, "vy": 0, "wz": 0, "t": 1.0}})
    await settle()
    assert link.last_cmd_vel == CmdVel(0.0, 0.0, 0.0, captured_at=43.0)
    await link.close()


async def test_pose_lines_land_in_last_pose():
    clock = Clock(7.0)
    link, proc = await make(clock=clock)
    proc.say({"pose": {"x": 1.5, "y": -2.0, "yaw": 0.5, "cov_xy": 0.04, "cov_yaw": 0.01, "t": 1.0}})
    await settle()
    assert link.last_pose == PoseSample(
        x_m=1.5, y_m=-2.0, yaw_rad=0.5, cov_xy=0.04, cov_yaw=0.01, captured_at=7.0)
    await link.close()


FRESH = {"lidar": 0.1, "front": 0.05, "back": 0.2, "t": 1.0}


async def test_scan_ages_are_none_before_any_report():
    link, proc = await make()
    assert link.last_scans is None
    for source in ("lidar", "front", "back"):
        assert link.scan_age_s(source) is None
    await link.close()


async def test_scan_lines_land_in_last_scans_stamped_on_receipt():
    clock = Clock(42.0)
    link, proc = await make(clock=clock)
    proc.say({"scans": FRESH})
    await settle()
    assert link.last_scans == ScanReport(ages={"lidar": 0.1, "front": 0.05, "back": 0.2}, captured_at=42.0)
    assert link.scan_age_s("lidar") == pytest.approx(0.1)
    assert link.scan_age_s("front") == pytest.approx(0.05)
    assert link.scan_age_s("back") == pytest.approx(0.2)
    await link.close()


async def test_scan_ages_grow_on_the_bridges_clock_until_the_next_report():
    """A child that stops reporting makes every scan read older, so a dead
    child reads as stale scans rather than as the last good report."""
    clock = Clock(10.0)
    link, proc = await make(clock=clock)
    proc.say({"scans": FRESH})
    await settle()
    clock.t = 10.5
    assert link.scan_age_s("lidar") == pytest.approx(0.6)
    assert link.scan_age_s("back", now=11.0) == pytest.approx(1.2)
    # A `now` before the report cannot make a scan look fresher than reported.
    assert link.scan_age_s("lidar", now=9.0) == pytest.approx(0.1)
    proc.say({"scans": {"lidar": 0.0, "front": 0.0, "back": 0.0, "t": 2.0}})
    await settle()
    assert link.scan_age_s("lidar") == pytest.approx(0.0)
    await link.close()


async def test_a_source_never_heard_reads_none():
    link, proc = await make()
    proc.say({"scans": {"lidar": 0.1, "front": None, "t": 1.0}})  # back missing
    await settle()
    assert link.scan_age_s("lidar") == pytest.approx(0.1)
    assert link.scan_age_s("front") is None
    assert link.scan_age_s("back") is None
    await link.close()


async def test_unknown_scan_sources_are_ignored():
    link, proc = await make()
    proc.say({"scans": {**FRESH, "rear_left": 0.0, "side": "x"}})
    await settle()
    assert set(link.last_scans.ages) == {"lidar", "front", "back"}
    assert link.scan_age_s("rear_left") is None
    await link.close()


@pytest.mark.parametrize("bad", [
    "not an object",
    {"lidar": -0.1, "front": 0.0, "back": 0.0},
    {"lidar": "0.1", "front": 0.0, "back": 0.0},
    {"lidar": True, "front": 0.0, "back": 0.0},
    {"lidar": 0.1, "front": [0.1], "back": 0.0},
])
async def test_a_malformed_scan_line_is_skipped_and_keeps_the_last_report(bad):
    clock = Clock(5.0)
    link, proc = await make(clock=clock)
    proc.say({"scans": FRESH})
    await settle()
    good = link.last_scans
    clock.t = 6.0
    proc.say({"scans": bad})
    await settle()
    assert link.last_scans is good
    assert link._skipped_lines == 1
    # The skipped line did not refresh anything: the ages kept growing.
    assert link.scan_age_s("lidar") == pytest.approx(1.1)
    await link.close()


@pytest.mark.parametrize("raw", [
    b'{"scans": {"lidar": NaN, "front": 0.0, "back": 0.0}}\n',
    b'{"scans": {"lidar": Infinity, "front": 0.0, "back": 0.0}}\n',
])
async def test_a_non_finite_scan_age_is_skipped(raw):
    link, proc = await make()
    proc.raw(raw)
    await settle()
    assert link.last_scans is None
    assert link.scan_age_s("lidar") is None
    await link.close()


async def test_an_age_too_large_for_a_float_is_skipped_not_fatal():
    # math.isfinite raises OverflowError on such an int; that must not reach
    # the reader loop, which would give up on the child.
    link, proc = await make()
    proc.raw(b'{"scans": {"lidar": 1' + b"0" * 400 + b', "front": 0.0, "back": 0.0}}\n')
    await settle()
    assert link.available
    assert link.last_scans is None
    await link.close()


async def test_a_non_finite_clock_reading_makes_every_scan_infinitely_old():
    link, proc = await make(clock=Clock(1.0))
    proc.say({"scans": FRESH})
    await settle()
    assert link.scan_age_s("lidar", now=math.nan) == math.inf
    await link.close()


async def test_the_childs_own_scan_report_parses():
    """The two halves of the protocol cannot drift apart unnoticed."""
    link, proc = await make(clock=Clock(3.0))
    proc.say({"scans": scan_report({"lidar": 0.9, "front": 0.8}, now=1.0)})
    await settle()
    assert link.scan_age_s("lidar") == pytest.approx(0.1)
    assert link.scan_age_s("front") == pytest.approx(0.2)
    assert link.scan_age_s("back") is None
    await link.close()


async def test_goal_state_tracks_the_childs_events():
    link, proc = await make()
    assert link.goal_state is None
    first = await link.send_goal(1.0, 2.0, None)
    for word in ("accepted", "succeeded"):
        proc.say({"goal_state": word, "goal": first})
        await settle()
        assert link.goal_state == word
    # A new goal has no answer yet: the previous goal's word must not stand for it.
    second = await link.send_goal(3.0, 4.0, 0.0)
    assert second == first + 1
    assert link.goal_state is None
    proc.say({"goal_state": "rejected", "goal": second})
    await settle()
    assert link.goal_state == "rejected"
    await link.close()


async def test_a_previous_goals_word_arriving_after_a_new_goal_is_ignored():
    """The stale-terminal-word gap (Task 5 review): a word for goal 1 already in
    the pipe when goal 2 is sent must never read as goal 2's outcome. The child
    echoes each goal's id, and only the latest goal's words count."""
    heard = []
    link, proc = await make()
    link.on_goal_state = lambda seq, word: heard.append((seq, word))
    first = await link.send_goal(1.0, 2.0, None)
    proc.say({"goal_state": "accepted", "goal": first})
    await settle()
    second = await link.send_goal(3.0, 4.0, None)
    proc.say({"goal_state": "succeeded", "goal": first})  # was in the pipe
    proc.say({"goal_state": "succeeded"})  # no id: cannot be attributed
    await settle()
    assert link.goal_state is None
    proc.say({"goal_state": "accepted", "goal": second})
    await settle()
    assert link.goal_state == "accepted"
    assert heard == [(first, "accepted"), (second, "accepted")]
    await link.close()


async def test_send_goal_drops_the_previous_goals_cmd_vel():
    """A sample steering toward the old goal must not be forwarded under the new one."""
    link, proc = await make()
    proc.say({"cmd_vel": {"vx": 0.3, "vy": 0.0, "wz": 0.0, "t": 1.0}})
    await settle()
    assert link.last_cmd_vel is not None
    await link.send_goal(1.0, 2.0, None)
    assert link.last_cmd_vel is None
    await link.close()


async def test_a_failing_read_gives_up_on_the_child_and_kills_it():
    """A child we can no longer hear must not keep a goal running behind us."""
    proc = FakeProcess()

    async def broken_readline():
        raise OSError("read failed")

    link, proc = await make(proc)
    proc.stdout.readline = broken_readline
    proc.say({"cmd_vel": {"vx": 0.1, "vy": 0.0, "wz": 0.0, "t": 1.0}})  # wake the reader
    await settle()
    assert not link.available
    assert "stdout failed" in link.unavailable_reason()
    assert ("kill",) in proc.log
    await link.close()


async def test_malformed_stdout_lines_are_logged_and_never_raise(caplog):
    link, proc = await make()
    proc.say({"cmd_vel": {"vx": 0.2, "vy": 0.0, "wz": 0.0, "t": 1.0}})
    await settle()
    good = link.last_cmd_vel
    with caplog.at_level(logging.WARNING, logger="robot_bridge.nav_link"):
        proc.raw(b'{"cmd_vel": {"vx": 0.\n')
        proc.raw(b"\xff\xfe\n")
        proc.raw(b"[1, 2]\n")
        proc.raw(b'{"cmd_vel": {"vx": NaN, "vy": 0, "wz": 0, "t": 1}}\n')
        proc.say({"cmd_vel": {"vx": "fast", "vy": 0, "wz": 0}})
        proc.say({"cmd_vel": {"vx": True, "vy": 0, "wz": 0}})
        proc.say({"pose": {"x": 1.0}})
        proc.say({"goal_state": "exploded"})
        proc.say({"surprise": 1})
        await settle()
    assert link.available
    assert link.last_cmd_vel is good  # nothing malformed replaced it
    assert link.last_pose is None and link.goal_state is None
    assert any("malformed" in r.getMessage() for r in caplog.records)
    # Still reading afterwards.
    proc.say({"cmd_vel": {"vx": 0.1, "vy": 0.0, "wz": 0.0, "t": 2.0}})
    await settle()
    assert link.last_cmd_vel.vx == 0.1
    await link.close()


async def test_child_errors_are_logged(caplog):
    link, proc = await make()
    with caplog.at_level(logging.WARNING, logger="robot_bridge.nav_link"):
        proc.say({"error": "navigate_to_pose action server is not available"})
        await settle()
    assert any("action server" in r.getMessage() for r in caplog.records)
    assert link.available
    await link.close()


# --- what the bridge sends --------------------------------------------------------


async def test_commands_are_one_line_each_and_the_child_accepts_them():
    link, proc = await make()
    first = await link.send_goal(1.0, 2.0, None)
    second = await link.send_goal(1.0, 2.0, math.pi / 2)
    placing = asyncio.ensure_future(link.set_initial_pose(0.5, -0.5, 0.1))
    checking = asyncio.ensure_future(link.check_localisation())
    await settle()
    assert await link.cancel_goal() is True
    assert proc.sent() == [
        {"goal": {"x": 1.0, "y": 2.0, "yaw": None, "id": first}},
        {"goal": {"x": 1.0, "y": 2.0, "yaw": math.pi / 2, "id": second}},
        {"initial_pose": {"x": 0.5, "y": -0.5, "yaw": 0.1, "id": 1}},
        {"locate_check": {"id": 2}},
        {"cancel": True},
    ]
    proc.say(initial_pose_result_line(1, False, "no_scan", (0.5, -0.5, 0.1), None))
    proc.say(locate_result_line(2, "ok", None, (0.5, -0.5, 0.1), (0.5, -0.5, 0.1), 0.8))
    await asyncio.gather(placing, checking)
    for raw in proc.stdin.written:
        assert raw.endswith(b"\n") and raw.count(b"\n") == 1
        assert isinstance(parse_command_line(raw.decode()), dict), raw
    await link.close()


async def test_send_goal_raises_when_the_child_is_unavailable():
    link, proc = await make()
    proc.die(1)
    await settle()
    with pytest.raises(NavLinkError, match="exited"):
        await link.send_goal(1.0, 2.0, None)
    with pytest.raises(NavLinkError, match="exited"):
        await link.set_initial_pose(1.0, 2.0, 0.0)
    assert proc.sent() == []
    await link.close()


async def test_cancel_goal_never_raises_when_the_child_is_unavailable():
    link, proc = await make()
    proc.die(1)
    await settle()
    assert await link.cancel_goal() is False
    assert proc.sent() == []
    await link.close()


async def test_a_failing_write_fails_the_link():
    link, proc = await make(FakeProcess(stdin_fail=BrokenPipeError("pipe")))
    with pytest.raises(NavLinkError, match="write failed"):
        await link.send_goal(1.0, 2.0, None)
    assert not link.available
    assert "write failed" in link.unavailable_reason()
    await link.close()


async def test_a_stalled_write_fails_the_link_and_kills_the_child(monkeypatch):
    monkeypatch.setattr(nav_link, "WRITE_TIMEOUT_S", 0.02)
    link, proc = await make()
    proc.stdin.stall = True
    assert await link.cancel_goal() is False
    assert not link.available
    assert "not reading" in link.unavailable_reason()
    assert ("kill",) in proc.log
    await link.close()


# --- close ---------------------------------------------------------------------------


async def test_close_cancels_the_goal_before_ending_the_child():
    link, proc = await make()
    await link.close()
    assert proc.log == [("write", {"cancel": True}), ("close_stdin",)]
    assert proc.returncode == 0  # it exited on EOF; no signal was needed
    assert not link.available


async def test_close_terminates_a_child_that_lingers_after_the_cancel(monkeypatch):
    monkeypatch.setattr(nav_link, "CLOSE_WAIT_S", 0.02)
    link, proc = await make(FakeProcess(exits_on_eof=False))
    await link.close()
    assert proc.log == [("write", {"cancel": True}), ("close_stdin",), ("terminate",)]


async def test_close_kills_a_child_that_ignores_terminate(monkeypatch):
    monkeypatch.setattr(nav_link, "CLOSE_WAIT_S", 0.02)
    monkeypatch.setattr(nav_link, "TERMINATE_WAIT_S", 0.02)
    link, proc = await make(FakeProcess(exits_on_eof=False, ignores_terminate=True))
    await link.close()
    assert proc.log == [
        ("write", {"cancel": True}), ("close_stdin",), ("terminate",), ("kill",)]


async def test_close_is_safe_twice_and_on_a_dead_child():
    link, proc = await make()
    proc.die(1)
    await settle()
    await link.close()
    await link.close()
    assert proc.log == []
    assert not link.available


# --- placing the robot and checking its pose (2026-11-11) ---------------------------
#
# The answers are built with the child's own line builders, so the two halves
# of this part of the protocol cannot drift apart either.


async def _requested(proc, key, count=1):
    for _ in range(50):
        sent = [entry[key] for entry in proc.sent() if key in entry]
        if len(sent) >= count:
            return sent[count - 1]
        await asyncio.sleep(0)
    raise AssertionError(f"no {key} reached the child")


async def test_set_initial_pose_returns_what_the_child_published():
    link, proc = await make()
    task = asyncio.ensure_future(link.set_initial_pose(-0.37, -0.79, 0.4))
    request = await _requested(proc, "initial_pose")
    proc.say(initial_pose_result_line(request["id"], True, None, (1.43, -0.79, -0.916), 0.85))
    assert await task == PlacedPose(True, None, 1.43, -0.79, -0.916, 0.85)
    await link.close()


async def test_an_unmatched_placement_carries_its_reason_and_the_operators_pose():
    link, proc = await make()
    task = asyncio.ensure_future(link.set_initial_pose(1.0, 2.0, 0.5))
    request = await _requested(proc, "initial_pose")
    proc.say(initial_pose_result_line(request["id"], False, "ambiguous", (1.0, 2.0, 0.5), 0.41))
    assert await task == PlacedPose(False, "ambiguous", 1.0, 2.0, 0.5, 0.41)
    await link.close()


async def test_set_initial_pose_with_no_answer_returns_none_rather_than_failing(caplog):
    """An older child sends no answer; the pose was handed over all the same."""
    proc = FakeProcess()
    proc.say({"ready": True})

    async def spawn():
        return proc

    link = NavLink(spawn, clock=Clock(), ready_timeout_s=1.0, result_timeout_s=0.02)
    await link.start()
    with caplog.at_level(logging.WARNING, logger="robot_bridge.nav_link"):
        assert await link.set_initial_pose(1.0, 2.0, 0.0) is None
    assert [entry for entry in proc.sent() if "initial_pose" in entry]
    assert any("initial pose sent" in r.getMessage() for r in caplog.records)
    await link.close()


async def test_check_localisation_returns_the_childs_answer():
    link, proc = await make()
    task = asyncio.ensure_future(link.check_localisation())
    request = await _requested(proc, "locate_check")
    proc.say(locate_result_line(request["id"], "reseeded", None, (4.05, -4.74, -1.876),
                                (3.844, -4.698, -1.871), 0.68, settled=True))
    assert await task == LocalisationCheck(
        "reseeded", None, (4.05, -4.74, -1.876), (3.844, -4.698, -1.871), 0.68, True)
    await link.close()


async def test_a_check_without_a_pose_reads_as_such():
    link, proc = await make()
    task = asyncio.ensure_future(link.check_localisation())
    request = await _requested(proc, "locate_check")
    proc.say(locate_result_line(request["id"], "unavailable", "no_pose", None, None, None))
    assert await task == LocalisationCheck("unavailable", "no_pose", None, None, None, False)
    await link.close()


async def test_an_unanswered_check_raises_rather_than_passing():
    proc = FakeProcess()
    proc.say({"ready": True})

    async def spawn():
        return proc

    link = NavLink(spawn, clock=Clock(), ready_timeout_s=1.0, result_timeout_s=0.02)
    await link.start()
    with pytest.raises(NavLinkError, match="no locate_check answer"):
        await link.check_localisation()
    await link.close()


async def test_a_child_that_dies_mid_check_fails_it_at_once_not_at_the_timeout():
    link, proc = await make()  # the default 8 s timeout: this must not wait for it
    task = asyncio.ensure_future(link.check_localisation())
    await _requested(proc, "locate_check")
    proc.die(1)
    with pytest.raises(NavLinkError, match="stdout closed"):
        await asyncio.wait_for(task, timeout=1.0)
    await link.close()


async def test_a_placement_whose_child_dies_returns_none_at_once():
    link, proc = await make()
    task = asyncio.ensure_future(link.set_initial_pose(1.0, 2.0, 0.0))
    await _requested(proc, "initial_pose")
    proc.die(1)
    assert await asyncio.wait_for(task, timeout=1.0) is None
    await link.close()


async def test_a_check_cannot_be_sent_to_an_unavailable_child():
    link, proc = await make()
    proc.die(1)
    await settle()
    with pytest.raises(NavLinkError, match="exited"):
        await link.check_localisation()
    assert proc.sent() == []
    await link.close()


async def test_answers_are_matched_by_number_and_strays_are_ignored():
    link, proc = await make()
    first = asyncio.ensure_future(link.check_localisation())
    second = asyncio.ensure_future(link.check_localisation())
    await _requested(proc, "locate_check", count=2)
    proc.say(locate_result_line(99, "lost", "poor_fit", (0, 0, 0), (0, 0, 0), 0.1))   # nobody asked
    proc.say(locate_result_line(2, "lost", "poor_fit", (1, 1, 1), (1, 1, 1), 0.2))
    proc.say(locate_result_line(1, "ok", None, (0, 0, 0), (0, 0, 0), 0.9))
    assert (await first).outcome == "ok"
    assert (await second).outcome == "lost"
    assert link.available
    await link.close()


@pytest.mark.parametrize("body", [
    {"outcome": "fine", "reason": None, "x": 0, "y": 0, "yaw": 0, "from": None, "fit": 0.9, "settled": False},
    {"outcome": "ok", "reason": None, "x": None, "y": None, "yaw": None, "from": None, "fit": 0.9,
     "settled": False},                                                 # a pass must say where
    {"outcome": "ok", "reason": None, "x": 0, "y": "0", "yaw": 0, "from": None, "fit": 0.9, "settled": False},
    {"outcome": "ok", "reason": None, "x": 0, "y": 0, "yaw": 0, "from": None, "fit": 1.5, "settled": False},
    {"outcome": "ok", "reason": None, "x": 0, "y": 0, "yaw": 0, "from": None, "fit": 0.9},
    "ok",
])
async def test_a_malformed_check_answer_is_never_read_as_a_pass(body):
    proc = FakeProcess()
    proc.say({"ready": True})

    async def spawn():
        return proc

    link = NavLink(spawn, clock=Clock(), ready_timeout_s=1.0, result_timeout_s=0.05)
    await link.start()
    task = asyncio.ensure_future(link.check_localisation())
    request = await _requested(proc, "locate_check")
    if isinstance(body, dict):
        body = {"id": request["id"], **body}
    proc.say({"locate_result": body})
    with pytest.raises(NavLinkError):
        await task
    assert link.available
    await link.close()


@pytest.mark.parametrize("body", [
    {"matched": True, "reason": "poor_fit", "x": 0, "y": 0, "yaw": 0, "fit": 0.9},   # matched, with a reason
    {"matched": False, "reason": None, "x": 0, "y": 0, "yaw": 0, "fit": None},       # unmatched, no reason
    {"matched": False, "reason": "because", "x": 0, "y": 0, "yaw": 0, "fit": None},
    {"matched": 1, "reason": None, "x": 0, "y": 0, "yaw": 0, "fit": 0.9},
    {"matched": True, "reason": None, "x": math.inf, "y": 0, "yaw": 0, "fit": 0.9},
])
async def test_a_malformed_placement_answer_reads_as_unconfirmed(body):
    proc = FakeProcess()
    proc.say({"ready": True})

    async def spawn():
        return proc

    link = NavLink(spawn, clock=Clock(), ready_timeout_s=1.0, result_timeout_s=0.05)
    await link.start()
    task = asyncio.ensure_future(link.set_initial_pose(0.0, 0.0, 0.0))
    request = await _requested(proc, "initial_pose")
    proc.raw((json.dumps({"initial_pose_result": {"id": request["id"], **body}}) + "\n").encode())
    assert await task is None
    await link.close()


# --- spawn -------------------------------------------------------------------------


async def test_spawn_passes_the_domain_and_the_speed_ceiling(monkeypatch):
    calls = []

    async def fake_exec(*args, **kwargs):
        calls.append((args, kwargs))
        return FakeProcess()

    monkeypatch.setattr(nav_link.asyncio, "create_subprocess_exec", fake_exec)
    spawn = nav_link.spawn_nav_relay("/usr/bin/python3", 7, 0.5)
    await spawn()

    (args, kwargs), = calls
    assert args[0] == "/usr/bin/python3"
    assert args[1].endswith("nav_relay_process.py")
    assert list(args[2:]) == ["--domain", "7", "--max-speed", "0.5", "--scan-hz", "2.0"]
    assert kwargs["stdin"] is asyncio.subprocess.PIPE
    assert kwargs["stdout"] is asyncio.subprocess.PIPE


# --- the scan feed ---------------------------------------------------------------

from nav_link import ScanSample  # noqa: E402
from nav_relay_process import scan_feed_line  # noqa: E402


async def test_scan_lines_are_handed_to_on_scan():
    link, proc = await make()
    heard = []
    link.on_scan = heard.append
    proc.say({"scan": {"t": 1_794_300_000.25, "pose": [1.0, 2.0, 0.5], "points": [[1.5, 2.0], [-0.25, 3]]}})
    await settle()
    assert heard == [ScanSample(1_794_300_000.25, (1.0, 2.0, 0.5), ((1.5, 2.0), (-0.25, 3.0)))]
    await link.close()


async def test_the_childs_own_scan_line_parses():
    """The child's line, as scan_feed_line builds it, is what NavLink reads."""
    link, proc = await make()
    heard = []
    link.on_scan = heard.append
    proc.say(scan_feed_line([2.0, 3.0], 0.0, math.pi / 2, 0.1, 30.0, (1.0, 1.0, 0.0),
                            (0.0, 0.0, 0.0, 1.0), 1_794_300_000.0))
    await settle()
    (sample,) = heard
    assert sample.points == ((3.0, 1.0), (1.0, 4.0)) and sample.pose == (1.0, 1.0, 0.0)
    await link.close()


async def test_scan_lines_without_a_listener_are_read_and_dropped():
    link, proc = await make()
    proc.say({"scan": {"t": 1.0, "pose": [0, 0, 0], "points": []}})
    await settle()
    assert link.available
    await link.close()


@pytest.mark.parametrize("bad", [
    "not an object",
    {"pose": [0, 0, 0], "points": []},                       # no t
    {"t": 0, "pose": [0, 0, 0], "points": []},               # no real stamp
    {"t": True, "pose": [0, 0, 0], "points": []},
    {"t": 1.0, "pose": [0, 0], "points": []},
    {"t": 1.0, "pose": [0, 0, "north"], "points": []},
    {"t": 1.0, "pose": {"x": 0, "y": 0, "yaw": 0}, "points": []},
    {"t": 1.0, "pose": [0, 0, 0], "points": "many"},
    {"t": 1.0, "pose": [0, 0, 0], "points": [[1.0, 2.0, 3.0]]},
    {"t": 1.0, "pose": [0, 0, 0], "points": [[1.0, None]]},
    {"t": 1.0, "pose": [0, 0, 0], "points": [[1.0, 2.0], [1e400, 0]]},
])
async def test_a_malformed_scan_line_is_skipped_and_warned_about_once(bad, caplog):
    link, proc = await make()
    heard = []
    link.on_scan = heard.append
    with caplog.at_level(logging.DEBUG, logger="robot_bridge.nav_link"):
        proc.say({"scan": bad})
        proc.say({"scan": bad})
        await settle()
    assert heard == [] and link.available
    warnings = [r for r in caplog.records if r.levelno == logging.WARNING and "malformed" in r.getMessage()]
    assert len(warnings) == 1  # then quietly counted
    await link.close()


async def test_non_finite_scan_numbers_from_the_wire_are_skipped():
    link, proc = await make()
    heard = []
    link.on_scan = heard.append
    proc.raw(b'{"scan": {"t": 1.0, "pose": [NaN, 0, 0], "points": []}}\n')
    proc.raw(b'{"scan": {"t": 1.0, "pose": [0, 0, 0], "points": [[Infinity, 0]]}}\n')
    await settle()
    assert heard == []
    await link.close()


async def test_a_failing_scan_listener_never_affects_the_link(caplog):
    link, proc = await make()

    def boom(sample):
        raise RuntimeError("listener broke")

    link.on_scan = boom
    with caplog.at_level(logging.WARNING, logger="robot_bridge.nav_link"):
        for _ in range(3):
            proc.say({"scan": {"t": 1.0, "pose": [0, 0, 0], "points": []}})
        proc.say({"cmd_vel": {"vx": 0.1, "vy": 0.0, "wz": 0.0, "t": 1.0}})
        await settle()
    assert link.available and link.last_cmd_vel.vx == 0.1
    assert sum("scan listener failed" in r.getMessage() for r in caplog.records) == 1


async def test_spawn_passes_the_scan_rate(monkeypatch):
    calls = []

    async def fake_exec(*args, **kwargs):
        calls.append(args)
        return FakeProcess()

    monkeypatch.setattr(nav_link.asyncio, "create_subprocess_exec", fake_exec)
    await nav_link.spawn_nav_relay("/usr/bin/python3", 0, 0.5, scan_hz=0)()
    (args,) = calls
    assert list(args[-2:]) == ["--scan-hz", "0.0"]


# --- the measured speed (THE MEASURED SPEED, 2026-11-11) ---------------------------


async def test_odom_lines_land_in_last_odom_and_body_velocity_ages_on_this_clock():
    clock = Clock(42.0)
    link, proc = await make(clock=clock)
    assert link.last_odom is None and link.body_velocity() is None
    proc.say({"odom": {"vx": 0.3, "vy": 0.01, "wz": -0.2, "n": 2, "t": 9999.0}})
    await settle()
    assert link.last_odom == nav_link.OdomTwist(vx=0.3, vy=0.01, wz=-0.2, captured_at=42.0)
    clock.t = 42.25
    assert link.body_velocity() == nav_link.BodyVelocity(vx=0.3, vy=0.01, wz=-0.2, age_s=0.25)
    assert link.body_velocity(now=43.0).age_s == pytest.approx(1.0)
    await link.close()


@pytest.mark.parametrize("bad", [
    {"vx": "fast", "vy": 0.0, "wz": 0.0},
    {"vx": float("nan"), "vy": 0.0, "wz": 0.0},
    {"vx": 0.1, "wz": 0.0},
    [0.1, 0.0, 0.0],
])
async def test_a_malformed_odom_line_is_skipped_and_the_last_good_one_ages(bad):
    clock = Clock(1.0)
    link, proc = await make(clock=clock)
    proc.say({"odom": {"vx": 0.2, "vy": 0.0, "wz": 0.1, "n": 1, "t": 0.0}})
    await settle()
    clock.t = 2.0
    proc.raw((json.dumps({"odom": bad}) + "\n").encode())
    await settle()
    assert link.last_odom.captured_at == 1.0
    assert link.body_velocity().age_s == pytest.approx(1.0)
    await link.close()


# --- idle re-localising (nav_relay_process.py IDLE RE-LOCALISING, 2026-11-11) ------

from nav_link import IDLE_LOST_LOG_EVERY_S, IdleRelocalisation  # noqa: E402
from nav_relay_process import idle_relocalise_line  # noqa: E402

BEFORE = (0.517, -1.223, math.radians(-56.9))
AFTER = (1.75, -0.82, math.radians(-61.0))


def _idle(outcome, reason=None, pose=None, fit=0.85, fit_before=0.42, oks=0):
    return idle_relocalise_line(outcome, reason, BEFORE, pose, fit, fit_before, oks)


async def test_an_idle_reseed_is_kept_counted_and_logged_at_info(caplog):
    clock = Clock(7.0)
    link, proc = await make(clock=clock)
    with caplog.at_level(logging.INFO, logger="robot_bridge.nav_link"):
        proc.say(_idle("reseeded", pose=AFTER, oks=4))
        await settle()
    sample = link.last_idle_relocalise
    assert isinstance(sample, IdleRelocalisation)
    assert (sample.outcome, sample.reason, sample.oks, sample.captured_at) == ("reseeded", None, 4, 7.0)
    assert sample.pose == pytest.approx(AFTER)
    assert sample.moved_m == pytest.approx(math.hypot(AFTER[0] - BEFORE[0], AFTER[1] - BEFORE[1]))
    assert sample.turned_deg == pytest.approx(-4.1)
    assert (sample.fit, sample.fit_before) == (0.85, 0.42)
    assert link.idle_relocalise_oks == 4
    record, = [r for r in caplog.records if "idle re-localisation" in r.getMessage()]
    assert record.levelno == logging.INFO
    assert "1.30 m and -4.1 deg" in record.getMessage() and "0.42 -> 0.85" in record.getMessage()
    await link.close()


async def test_idle_oks_add_up_across_lines():
    link, proc = await make()
    proc.say(_idle("lost", "poor_fit", fit=0.3, fit_before=0.3, oks=5))
    proc.say(_idle("dropped", "moved", pose=AFTER, oks=2))
    await settle()
    assert link.idle_relocalise_oks == 7
    assert link.last_idle_relocalise.outcome == "dropped"
    await link.close()


async def test_a_lost_robot_is_warned_about_at_most_once_a_minute(caplog):
    clock = Clock(100.0)
    link, proc = await make(clock=clock)

    async def lost_at(t):
        clock.t = t
        proc.say(_idle("lost", "ambiguous", fit=0.38, fit_before=0.38))
        await settle()

    def warnings():
        return [r.getMessage() for r in caplog.records
                if r.levelno == logging.WARNING and "idle re-localisation" in r.getMessage()]

    with caplog.at_level(logging.DEBUG, logger="robot_bridge.nav_link"):
        await lost_at(100.0)
        assert len(warnings()) == 1 and "ambiguous" in warnings()[0] and "0.38" in warnings()[0]
        await lost_at(130.0)
        await lost_at(100.0 + IDLE_LOST_LOG_EVERY_S - 0.1)
        assert len(warnings()) == 1
        await lost_at(100.0 + IDLE_LOST_LOG_EVERY_S)
        assert len(warnings()) == 2 and "2 more since the last warning" in warnings()[1]
    await link.close()


@pytest.mark.parametrize("outcome,reason", [("dropped", "goal_active"), ("unavailable", "no_scan")])
async def test_routine_idle_outcomes_are_not_logged_above_debug(caplog, outcome, reason):
    link, proc = await make()
    with caplog.at_level(logging.INFO, logger="robot_bridge.nav_link"):
        proc.say(_idle(outcome, reason, pose=AFTER if outcome == "dropped" else None))
        await settle()
    assert not [r for r in caplog.records if "idle" in r.getMessage()]
    assert link.last_idle_relocalise.outcome == outcome
    await link.close()


async def test_a_fit_of_zero_is_an_answer_not_a_malformed_line():
    link, proc = await make()
    proc.say(_idle("lost", "poor_fit", fit=0.0, fit_before=0.0))
    await settle()
    assert link.last_idle_relocalise.fit == 0.0 and link._skipped_lines == 0
    await link.close()


@pytest.mark.parametrize("change", [
    {"outcome": "ok"},                                 # never sent, so never believed
    {"outcome": "reseeded", "x": None, "y": None, "yaw": None},  # a correction with no pose
    {"outcome": "reseeded", "moved_m": None},
    {"fit": 1.5},
    {"fit_before": "high"},
    {"moved_m": float("inf")},
    {"oks": -1},
    {"oks": True},
    {"oks": 1.0},
    {"x": 1.0, "y": None},
    {"reason": 5},
])
async def test_a_malformed_idle_line_is_skipped(change):
    link, proc = await make()
    body = _idle("reseeded", pose=AFTER, oks=3)["idle_relocalise"]
    body.update(change)
    proc.raw((json.dumps({"idle_relocalise": body}) + "\n").encode())
    await settle()
    assert link.last_idle_relocalise is None and link.idle_relocalise_oks == 0
    assert link._skipped_lines == 1
    await link.close()


async def test_spawn_turns_idle_relocalising_off_only_when_asked(monkeypatch):
    calls = []

    async def fake_exec(*args, **kwargs):
        calls.append(args)
        return FakeProcess()

    monkeypatch.setattr(nav_link.asyncio, "create_subprocess_exec", fake_exec)
    await nav_link.spawn_nav_relay("/usr/bin/python3", 0, 0.5)()
    await nav_link.spawn_nav_relay("/usr/bin/python3", 0, 0.5, idle_relocalise=False)()
    on, off = calls
    assert "--no-idle-relocalise" not in on
    assert list(off[-1:]) == ["--no-idle-relocalise"]
    # The child's own parser reads what the bridge passes.
    from nav_relay_process import parse_args
    assert parse_args(list(off[2:]))[3] is False and parse_args(list(on[2:]))[3] is True


# --- the walk check (nav_relay_process.py WALK CHECK, 2026-11-11) ---------------------

from nav_link import WalkCheckSample  # noqa: E402
from nav_relay_process import walk_check_line  # noqa: E402
from scan_locate import WalkCheck  # noqa: E402

GOOD = WalkCheck(0.82, 0.7, (1.0, 2.0, 0.3), 0.84, 0.72, 0.03, 0.5)


def _walk(goal, outcome="checked", reason=None, result=GOOD, jump=(0.02, 0.4, 1.0), pose_from="stamped"):
    checked = outcome == "checked"
    return walk_check_line(goal, outcome, reason, result if checked else None, jump, 0.1, 9.0,
                           pose_from if checked else None)


async def test_a_walk_check_about_the_latest_goal_is_kept_and_handed_on():
    clock = Clock(12.0)
    link, proc = await make(clock=clock)
    heard = []
    link.on_walk_check = heard.append
    seq = await link.send_goal(1.0, 2.0, None)
    proc.say(_walk(seq))
    await settle()
    sample, = heard
    assert isinstance(sample, WalkCheckSample) and link.last_walk_check is sample
    assert (sample.goal, sample.outcome, sample.reason, sample.captured_at) == (seq, "checked", None, 12.0)
    assert (sample.fit, sample.best_fit, sample.score, sample.best_score) == (0.82, 0.84, 0.7, 0.72)
    assert (sample.offset_m, sample.offset_deg, sample.jump_m, sample.jump_deg, sample.jump_s) == (
        0.03, 0.5, 0.02, 0.4, 1.0)
    assert sample.pose_from == "stamped"
    await link.close()


async def test_a_check_made_at_the_latest_transform_says_so():
    link, proc = await make()
    seq = await link.send_goal(1.0, 2.0, None)
    proc.say(_walk(seq, pose_from="latest"))
    await settle()
    assert link.last_walk_check.pose_from == "latest"
    await link.close()


async def test_a_walk_check_about_an_earlier_goal_is_dropped():
    link, proc = await make()
    heard = []
    link.on_walk_check = heard.append
    first = await link.send_goal(1.0, 2.0, None)
    await link.send_goal(3.0, 4.0, None)
    proc.say(_walk(first))
    await settle()
    assert heard == [] and link.last_walk_check is None and link._skipped_lines == 0
    await link.close()


async def test_a_new_goal_forgets_the_last_walk_check():
    link, proc = await make()
    seq = await link.send_goal(1.0, 2.0, None)
    proc.say(_walk(seq))
    await settle()
    assert link.last_walk_check is not None
    await link.send_goal(3.0, 4.0, None)
    assert link.last_walk_check is None
    await link.close()


@pytest.mark.parametrize("outcome,reason", [("skipped", "turning"), ("unavailable", "no_pose")])
async def test_skipped_and_unavailable_checks_carry_no_match_numbers(outcome, reason):
    link, proc = await make()
    seq = await link.send_goal(1.0, 2.0, None)
    proc.say(_walk(seq, outcome, reason, jump=None))
    await settle()
    sample = link.last_walk_check
    assert (sample.outcome, sample.reason, sample.fit, sample.offset_m, sample.jump_m) == (
        outcome, reason, None, None, None)
    await link.close()


@pytest.mark.parametrize("change", [
    {"outcome": "ok"},
    {"reason": "turning"},                 # a checked line has no reason
    {"outcome": "skipped", "reason": None},
    {"outcome": "skipped", "reason": "bored"},
    {"outcome": "unavailable", "reason": "no_map"},  # ...and carries no match numbers
    {"fit": None},                         # a checked line carries all of them
    {"fit": 1.2},
    {"best_score": -0.1},
    {"offset_m": -0.1},
    {"offset_deg": float("nan")},
    {"jump_m": "far"},
    {"goal": None},
    {"goal": True},
    {"goal": -1},
    {"pose_from": None},                   # a checked line says where its pose came from
    {"pose_from": "guessed"},
])
async def test_a_malformed_walk_check_is_skipped(change):
    link, proc = await make()
    heard = []
    link.on_walk_check = heard.append
    seq = await link.send_goal(1.0, 2.0, None)
    body = {**_walk(seq)["walk_check"], **change}
    proc.raw((json.dumps({"walk_check": body}) + "\n").encode())
    await settle()
    assert heard == [] and link.last_walk_check is None and link._skipped_lines == 1
    await link.close()


async def test_a_walk_check_listener_that_raises_does_not_break_the_link():
    link, proc = await make()

    def boom(sample):
        raise RuntimeError("listener")

    link.on_walk_check = boom
    seq = await link.send_goal(1.0, 2.0, None)
    proc.say(_walk(seq))
    proc.say({"cmd_vel": {"vx": 0.1, "vy": 0.0, "wz": 0.0, "t": 0.0}})
    await settle()
    assert link.available and link.last_cmd_vel is not None
    await link.close()


async def test_spawn_turns_the_walk_check_off_only_when_asked(monkeypatch):
    calls = []

    async def fake_exec(*args, **kwargs):
        calls.append(args)
        return FakeProcess()

    monkeypatch.setattr(nav_link.asyncio, "create_subprocess_exec", fake_exec)
    await nav_link.spawn_nav_relay("/usr/bin/python3", 0, 0.5)()
    await nav_link.spawn_nav_relay("/usr/bin/python3", 0, 0.5, walk_check=False)()
    await nav_link.spawn_nav_relay("/usr/bin/python3", 0, 0.5, idle_relocalise=False, walk_check=False)()
    on, off, both = calls
    assert "--no-walk-check" not in on and "--no-walk-check" in off
    from nav_relay_process import parse_args
    assert parse_args(list(on[2:]))[4] is True and parse_args(list(off[2:]))[4] is False
    assert parse_args(list(both[2:]))[3:] == (False, False)
