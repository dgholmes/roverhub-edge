"""ChildSupervisor and the links' restarts (tracker 2-07): a dead /joy
publisher or nav relay comes back with backoff, what depended on it stops
first, and the gates say why -- and when -- while it is down."""
import asyncio
import logging

import pytest

import test_joy_link as joy_fakes
import test_nav_link as nav_fakes
from child_supervisor import ChildSupervisor
from joy_link import JoyLink
from nav_link import NavLink


async def settle(n=10):
    for _ in range(n):
        await asyncio.sleep(0)


async def until(predicate, timeout=2.0):
    async def poll():
        while not predicate():
            await asyncio.sleep(0.001)
    await asyncio.wait_for(poll(), timeout)


class Spawner:
    """Hands out a fresh fake process per spawn, and remembers them."""

    def __init__(self, make, ready=True, fail_first=0):
        self.make = make
        self.ready = ready
        self.fail_first = fail_first
        self.procs = []

    async def __call__(self):
        if self.fail_first:
            self.fail_first -= 1
            raise FileNotFoundError("no such interpreter")
        proc = self.make()
        if self.ready:
            proc.say({"ready": True})
        self.procs.append(proc)
        return proc


def _supervisor(link, **kw):
    kw.setdefault("backoff_min_s", 0.01)
    kw.setdefault("backoff_max_s", 0.04)
    kw.setdefault("poll_s", 0.002)
    return ChildSupervisor("test child", link, **kw)


async def _run(supervisor):
    stop = asyncio.Event()
    task = asyncio.create_task(supervisor.run(stop))
    return stop, task


async def _end(stop, task, link):
    stop.set()
    await asyncio.wait_for(task, 1.0)
    await link.close()


# --- backoff ------------------------------------------------------------------------


def test_backoff_doubles_up_to_the_cap():
    supervisor = ChildSupervisor("x", object(), backoff_min_s=1.0, backoff_max_s=60.0)
    assert [supervisor.backoff_s(n) for n in range(1, 9)] == [1, 2, 4, 8, 16, 32, 60, 60]


# --- the joy publisher -----------------------------------------------------------------


async def test_a_dead_joy_child_is_restarted_and_publishes_again(caplog):
    spawner = Spawner(joy_fakes.FakeProcess)
    link = JoyLink(spawner, clock=joy_fakes.Clock())
    supervisor = _supervisor(link)
    with caplog.at_level(logging.WARNING, logger="robot_bridge.child_supervisor"):
        stop, task = await _run(supervisor)
        await until(lambda: link.available)
        spawner.procs[0].die(-11)
        await until(lambda: len(spawner.procs) == 2 and link.available)
    assert link.restarts == 1 and supervisor.deaths == 1
    assert await link.publish(joy_fakes.AXES, joy_fakes.BUTTONS) is True
    assert spawner.procs[1].stdin.written and not spawner.procs[0].stdin.written
    died = [r.getMessage() for r in caplog.records if "child died" in r.getMessage()]
    assert len(died) == 1 and "exit code -11" in died[0]
    await until(lambda: link.restart_note is None)  # cleared once it is seen back
    await _end(stop, task, link)


async def test_while_down_the_reason_says_when_it_comes_back():
    spawner = Spawner(joy_fakes.FakeProcess)
    link = JoyLink(spawner, clock=joy_fakes.Clock())
    downs = []
    gate = asyncio.Event()

    async def on_down(reason):
        downs.append((reason, link.unavailable_reason()))
        await gate.wait()  # hold the supervisor here, with the child down

    stop, task = await _run(_supervisor(link, on_down=on_down))
    await until(lambda: link.available)
    spawner.procs[0].die(1)
    await until(lambda: downs)
    reason, shown = downs[0]
    assert reason == "joy publisher exited (code 1)"
    assert shown.startswith("joy publisher exited (code 1) -- restarting in")
    assert "(restart 1)" in shown
    gate.set()
    await until(lambda: link.available)
    await _end(stop, task, link)


async def test_a_failed_link_is_reaped_and_restarted():
    """A child the link gave up on (not keeping up) is killed by the link and
    replaced -- never written to again."""
    spawner = Spawner(joy_fakes.FakeProcess)
    link = JoyLink(spawner, clock=joy_fakes.Clock())
    stop, task = await _run(_supervisor(link))
    await until(lambda: link.available)
    link.fail("joy publish stalled")
    await until(lambda: len(spawner.procs) == 2 and link.available)
    assert spawner.procs[0].killed
    await _end(stop, task, link)


async def test_spawn_failures_back_off_and_recover():
    spawner = Spawner(joy_fakes.FakeProcess, fail_first=3)
    link = JoyLink(spawner, clock=joy_fakes.Clock())
    supervisor = _supervisor(link)
    stop, task = await _run(supervisor)
    await until(lambda: link.available)
    assert supervisor.deaths == 3 and supervisor.failures == 3
    await _end(stop, task, link)


async def test_the_backoff_starts_again_after_a_stable_run():
    clock = joy_fakes.Clock()
    spawner = Spawner(joy_fakes.FakeProcess)
    link = JoyLink(spawner, clock=clock)
    supervisor = _supervisor(link, clock=clock, stable_s=60.0)
    stop, task = await _run(supervisor)
    for n in range(1, 3):
        await until(lambda: link.available)
        await settle()
        spawner.procs[-1].die(1)
        await until(lambda n=n: supervisor.deaths == n)
    await until(lambda: link.available)
    await asyncio.sleep(0.02)  # the supervisor has seen it up
    assert supervisor.failures == 2
    clock.t += 61.0
    await until(lambda: supervisor.failures == 0)
    await _end(stop, task, link)


async def test_a_closed_link_is_never_restarted():
    spawner = Spawner(joy_fakes.FakeProcess)
    link = JoyLink(spawner, clock=joy_fakes.Clock())
    stop, task = await _run(_supervisor(link))
    await until(lambda: link.available)
    await link.close()
    await asyncio.wait_for(task, 1.0)  # the supervisor ends with the link
    assert len(spawner.procs) == 1
    await link.restart()  # and a restart after close does nothing
    assert len(spawner.procs) == 1
    stop.set()


async def test_a_restart_resets_what_the_dead_child_said():
    spawner = Spawner(joy_fakes.FakeProcess)
    link = JoyLink(spawner, clock=joy_fakes.Clock())
    await link.start()
    spawner.procs[0].say({"readers": 2})
    await settle()
    assert link.readers == 2 and link.available
    spawner.procs[0].die(1)
    await settle()
    assert link.down_reason() == "joy publisher exited (code 1)"
    spawner.ready = False
    await link.restart()
    assert link.down_reason() is None and link.readers == 0
    assert link.unavailable_reason() == "joy publisher not ready yet"
    await link.close()


async def test_down_reason_is_none_until_started_and_after_close():
    link = JoyLink(Spawner(joy_fakes.FakeProcess), clock=joy_fakes.Clock())
    assert link.down_reason() is None
    await link.start()
    await link.close()
    assert link.down_reason() is None


# --- the nav relay ---------------------------------------------------------------------


async def test_a_dead_nav_relay_is_restarted_keeping_its_listeners():
    spawner = Spawner(nav_fakes.FakeProcess)
    link = NavLink(spawner, clock=nav_fakes.Clock(), ready_timeout_s=1.0)
    heard = []
    link.on_goal_state = lambda seq, word: heard.append((seq, word))
    stop, task = await _run(_supervisor(link))
    await until(lambda: link.available)
    seq = await link.send_goal(1.0, 2.0, None)
    spawner.procs[0].die(-9)
    await until(lambda: len(spawner.procs) == 2 and link.available)
    assert link.restarts == 1
    # The numbering carries on, and the fresh child's words reach the listener.
    seq2 = await link.send_goal(3.0, 4.0, None)
    assert seq2 == seq + 1
    spawner.procs[1].say({"goal_state": "accepted", "goal": seq2})
    await until(lambda: heard)
    assert heard == [(seq2, "accepted")]
    await _end(stop, task, link)


async def test_a_nav_restart_drops_the_dead_childs_cmd_vel_and_fails_waiters():
    spawner = Spawner(nav_fakes.FakeProcess)
    link = NavLink(spawner, clock=nav_fakes.Clock(), ready_timeout_s=1.0, result_timeout_s=5.0)
    await link.start()
    spawner.procs[0].say({"cmd_vel": {"vx": 0.3, "vy": 0.0, "wz": 0.0}})
    await settle()
    assert link.last_cmd_vel is not None
    waiting = asyncio.create_task(link.set_initial_pose(0.0, 0.0, 0.0))
    await settle()
    spawner.procs[0].returncode = -9  # dead, stdout not yet at EOF
    await link.restart()
    assert link.last_cmd_vel is None
    assert await asyncio.wait_for(waiting, 1.0) is None  # unconfirmed, not hung
    assert link.available
    await link.close()


async def test_a_nav_relay_that_never_comes_ready_is_retried():
    spawner = Spawner(nav_fakes.FakeProcess, ready=False)
    link = NavLink(spawner, clock=nav_fakes.Clock(), ready_timeout_s=0.02)
    reasons = []

    async def on_down(reason):
        reasons.append(reason)

    supervisor = _supervisor(link, on_down=on_down)
    stop, task = await _run(supervisor)
    await until(lambda: supervisor.deaths >= 2)
    assert all("not ready within" in reason for reason in reasons)
    spawner.ready = True
    await until(lambda: link.available)
    await _end(stop, task, link)


async def test_on_down_runs_before_the_restart_and_a_failing_one_does_not_stop_it():
    spawner = Spawner(nav_fakes.FakeProcess)
    link = NavLink(spawner, clock=nav_fakes.Clock(), ready_timeout_s=1.0)
    order = []

    async def on_down(reason):
        order.append(("down", len(spawner.procs), link.available))
        raise RuntimeError("boom")

    stop, task = await _run(_supervisor(link, on_down=on_down))
    await until(lambda: link.available)
    spawner.procs[0].die(1)
    await until(lambda: len(spawner.procs) == 2 and link.available)
    assert order == [("down", 1, False)]
    await _end(stop, task, link)


@pytest.mark.parametrize("which", ["joy", "nav"])
async def test_the_supervisor_starts_a_link_nobody_started(which):
    if which == "joy":
        spawner = Spawner(joy_fakes.FakeProcess)
        link = JoyLink(spawner, clock=joy_fakes.Clock())
    else:
        spawner = Spawner(nav_fakes.FakeProcess)
        link = NavLink(spawner, clock=nav_fakes.Clock(), ready_timeout_s=1.0)
    stop, task = await _run(_supervisor(link))
    await until(lambda: link.available)
    assert len(spawner.procs) == 1
    await _end(stop, task, link)
