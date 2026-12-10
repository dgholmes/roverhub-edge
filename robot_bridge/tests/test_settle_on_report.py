"""The stand-up chains' faster settle (2026-12-10): set_state(...,
settle_on_report=True) ends once the robot reports the target state plus
SETTLE_REPORTED_MARGIN_S, with the SDK's fixed DEFAULT_STATE_SETTLE_S as the
upper bound. Gesture waits (STATE_SETTLE_S, ATOMIC_ACTION_SETTLE_S) are never
shortened, and the default set_state keeps the fixed wait."""

import asyncio

import pytest

from dobot_adapter import (
    SETTLE_REPORT_POLL_S,
    SETTLE_REPORTED_MARGIN_S,
    DobotAdapter,
    SdkExecutionError,
)
from fake_robot_client import FakeRobotClient


class _Clock:
    """A fake asyncio.sleep: each sleep advances `now` and yields. The full
    settle (the bound) is held open until `release_bound` is set, so a test
    sees which wait ended the settle."""

    def __init__(self):
        self.now = 0.0
        self.slept = []
        self.release_bound = asyncio.Event()

    async def sleep(self, seconds):
        self.slept.append(seconds)
        if seconds == DobotAdapter.DEFAULT_STATE_SETTLE_S:
            await self.release_bound.wait()
            return
        self.now += seconds
        await asyncio.sleep(0)


async def _adapter(clock, client=None):
    client = client or FakeRobotClient(robot_type="quad")
    adapter = DobotAdapter(lambda: client, sleep=clock.sleep)
    await adapter.connect()
    return adapter, client


async def test_a_reported_state_ends_the_settle_after_the_margin():
    clock = _Clock()
    adapter, client = await _adapter(clock)
    client._state = "stand_down"

    await asyncio.wait_for(adapter.set_state("balance_stand", settle_on_report=True), 2.0)

    # The fake reports the target at the first read: one margin, no polls.
    assert SETTLE_REPORTED_MARGIN_S in clock.slept
    assert SETTLE_REPORT_POLL_S not in clock.slept
    assert not clock.release_bound.is_set()


async def test_a_state_reported_late_is_polled_for():
    clock = _Clock()
    adapter, client = await _adapter(clock)
    reads = []
    real_read = client.get_current_state_name

    def late():
        reads.append(1)
        return "stand_down" if len(reads) < 4 else real_read()

    client.get_current_state_name = late
    await asyncio.wait_for(adapter.set_state("balance_stand", settle_on_report=True), 2.0)

    assert clock.slept.count(SETTLE_REPORT_POLL_S) == 3
    assert clock.slept[-1] == SETTLE_REPORTED_MARGIN_S


async def test_a_state_never_reported_waits_out_the_full_settle():
    clock = _Clock()
    adapter, client = await _adapter(clock)
    client.get_current_state_name = lambda: "stand_down"

    task = asyncio.ensure_future(adapter.set_state("balance_stand", settle_on_report=True))
    for _ in range(50):
        await asyncio.sleep(0)
    assert not task.done()  # still polling, bounded only by the full settle
    assert DobotAdapter.DEFAULT_STATE_SETTLE_S in clock.slept

    clock.release_bound.set()
    await asyncio.wait_for(task, 2.0)
    assert SETTLE_REPORTED_MARGIN_S not in clock.slept


async def test_a_failing_read_is_retried_until_the_bound():
    clock = _Clock()
    adapter, client = await _adapter(clock)

    def broken():
        raise RuntimeError("read failed")

    client.get_current_state_name = broken
    task = asyncio.ensure_future(adapter.set_state("walk", settle_on_report=True))
    for _ in range(20):
        await asyncio.sleep(0)
    assert not task.done()
    clock.release_bound.set()
    await asyncio.wait_for(task, 2.0)


async def test_an_estop_during_the_settle_ends_it_at_once():
    clock = _Clock()
    adapter, client = await _adapter(clock)
    client.get_current_state_name = lambda: "stand_down"  # never reported

    task = asyncio.ensure_future(adapter.set_state("balance_stand", settle_on_report=True))
    for _ in range(10):
        await asyncio.sleep(0)
    await adapter.cancel_motions("E-Stop")

    with pytest.raises(SdkExecutionError):
        await asyncio.wait_for(task, 1.0)
    assert not clock.release_bound.is_set()


async def test_without_the_flag_the_settle_stays_fixed():
    clock = _Clock()
    adapter, _client = await _adapter(clock)

    task = asyncio.ensure_future(adapter.set_state("balance_stand"))
    for _ in range(20):
        await asyncio.sleep(0)
    assert not task.done()  # the robot reports balance_stand, but nobody asked
    assert SETTLE_REPORTED_MARGIN_S not in clock.slept
    clock.release_bound.set()
    await asyncio.wait_for(task, 1.0)


@pytest.mark.parametrize("gesture", ["recovery", "jump"])
async def test_a_documented_wait_is_never_shortened(gesture):
    """STATE_SETTLE_S targets wait out their length even when reported."""
    slept = []

    async def sleep(seconds):
        slept.append(seconds)

    client = FakeRobotClient(robot_type="quad")
    adapter = DobotAdapter(lambda: client, sleep=sleep)
    await adapter.connect()
    await adapter.set_state(gesture, settle_on_report=True)

    assert slept == [adapter.state_settle_s(gesture)]
