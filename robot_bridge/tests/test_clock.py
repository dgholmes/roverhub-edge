"""Tests for clock.py: timestamps anchored to the backend's clock, so a device
that booted with a wrong system clock still stamps its messages correctly."""

import asyncio
from datetime import datetime, timezone

import pytest

import clock


class FakeTime:
    def __init__(self, wall_s: float, mono_s: float = 1000.0):
        self.wall_s = wall_s
        self.mono_s = mono_s

    def wall(self) -> float:
        return self.wall_s

    def mono(self) -> float:
        return self.mono_s

    def advance(self, s: float) -> None:
        self.wall_s += s
        self.mono_s += s


SERVER_MS = 1_794_287_000_000  # 2026-11-10 ~14:43 KST
SKEW_S = 37 * 60               # the Jetson booted 37 min slow on 2026-11-10


def make(fake: FakeTime) -> clock.AnchoredClock:
    return clock.AnchoredClock(wall=fake.wall, mono=fake.mono)


def test_uses_the_system_clock_before_any_sync():
    fake = FakeTime(wall_s=SERVER_MS / 1000 - SKEW_S)
    c = make(fake)
    assert c.now().timestamp() == pytest.approx(fake.wall_s)
    assert c.offset_s is None


def test_anchors_to_the_server_time_from_a_sync():
    fake = FakeTime(wall_s=SERVER_MS / 1000 - SKEW_S)
    c = make(fake)
    c.anchor(SERVER_MS / 1000, rtt_s=0.0)
    assert c.now().timestamp() == pytest.approx(SERVER_MS / 1000)
    assert c.offset_s == pytest.approx(SKEW_S)


def test_is_synced_only_after_a_sync(monkeypatch):
    fake = FakeTime(wall_s=SERVER_MS / 1000 - SKEW_S)
    c = make(fake)
    assert c.synced is False
    c.anchor(SERVER_MS / 1000, rtt_s=0.1)
    assert c.synced is True
    # The module-level answer is the shared clock's.
    monkeypatch.setattr(clock, "CLOCK", c)
    assert clock.clock_synced() is True
    monkeypatch.setattr(clock, "CLOCK", make(fake))
    assert clock.clock_synced() is False


def test_adds_half_the_round_trip():
    fake = FakeTime(wall_s=SERVER_MS / 1000)
    c = make(fake)
    c.anchor(SERVER_MS / 1000, rtt_s=0.2)
    assert c.now().timestamp() == pytest.approx(SERVER_MS / 1000 + 0.1)


def test_advances_with_the_monotonic_clock():
    fake = FakeTime(wall_s=SERVER_MS / 1000 - SKEW_S)
    c = make(fake)
    c.anchor(SERVER_MS / 1000, rtt_s=0.0)
    fake.advance(12.5)
    assert c.now().timestamp() == pytest.approx(SERVER_MS / 1000 + 12.5)


def test_is_not_thrown_by_ntp_stepping_the_system_clock_after_a_sync():
    # The 2026-11-10 failure in reverse: NTP corrects the system clock 70 s
    # after boot. An offset added to the wall clock would then double the
    # correction and stamp everything 37 min in the future.
    fake = FakeTime(wall_s=SERVER_MS / 1000 - SKEW_S)
    c = make(fake)
    c.anchor(SERVER_MS / 1000, rtt_s=0.0)
    fake.wall_s += SKEW_S  # NTP step
    fake.advance(1.0)
    assert c.now().timestamp() == pytest.approx(SERVER_MS / 1000 + 1.0)


def test_now_is_timezone_aware_utc():
    c = make(FakeTime(wall_s=SERVER_MS / 1000))
    assert c.now().tzinfo == timezone.utc
    c.anchor(SERVER_MS / 1000, rtt_s=0.0)
    assert c.now().tzinfo == timezone.utc


def test_server_time_prefers_the_body_field():
    assert clock.server_time_s({"status": "ok", "server_time_ms": SERVER_MS}, "Tue, 10 Nov 2026 05:43:20 GMT") == SERVER_MS / 1000


def test_server_time_falls_back_to_the_date_header():
    expected = datetime(2026, 11, 10, 5, 43, 20, tzinfo=timezone.utc).timestamp()
    assert clock.server_time_s({"status": "ok"}, "Tue, 10 Nov 2026 05:43:20 GMT") == expected


def test_server_time_is_none_with_nothing_usable():
    assert clock.server_time_s({"status": "ok"}, None) is None
    assert clock.server_time_s(None, "not a date") is None


def test_sync_once_anchors_from_a_fetch():
    fake = FakeTime(wall_s=SERVER_MS / 1000 - SKEW_S)
    c = make(fake)

    def fetch(url):
        assert url == "http://backend:8000/healthz"
        fake.advance(0.1)
        return {"status": "ok", "server_time_ms": SERVER_MS}, None

    assert c.sync_once("http://backend:8000", fetch) is True
    # Fetch took 0.1 s; the answer is placed at its midpoint.
    assert c.now().timestamp() == pytest.approx(SERVER_MS / 1000 + 0.05)


def test_sync_once_keeps_the_previous_anchor_when_the_fetch_fails():
    fake = FakeTime(wall_s=SERVER_MS / 1000 - SKEW_S)
    c = make(fake)
    c.anchor(SERVER_MS / 1000, rtt_s=0.0)

    def fetch(url):
        raise OSError("Network is unreachable")

    assert c.sync_once("http://backend:8000", fetch) is False
    assert c.now().timestamp() == pytest.approx(SERVER_MS / 1000)


def test_run_retries_quickly_until_the_first_sync_then_slows_down():
    fake = FakeTime(wall_s=SERVER_MS / 1000 - SKEW_S)
    c = make(fake)
    calls = []
    sleeps = []

    def fetch(url):
        calls.append(url)
        if len(calls) < 3:
            raise OSError("down")
        return {"server_time_ms": SERVER_MS}, None

    async def sleep(s):
        sleeps.append(s)
        if len(sleeps) >= 4:
            raise asyncio.CancelledError

    async def go():
        with pytest.raises(asyncio.CancelledError):
            await c.run("http://backend:8000", fetch=fetch, sleep=sleep, retry_s=5, resync_s=600)

    asyncio.run(go())
    assert sleeps == [5, 5, 600, 600]
    assert c.offset_s is not None


def test_module_level_utc_now_uses_the_shared_clock(monkeypatch):
    fake = FakeTime(wall_s=SERVER_MS / 1000 - SKEW_S)
    shared = make(fake)
    monkeypatch.setattr(clock, "CLOCK", shared)
    shared.anchor(SERVER_MS / 1000, rtt_s=0.0)
    assert clock.utc_now().timestamp() == pytest.approx(SERVER_MS / 1000)


def test_no_bridge_module_stamps_from_the_system_clock():
    """Every time the bridge sends must come from clock.utc_now(). The one
    exception is the voice command's DDS header, which goes to the robot."""
    import pathlib
    import re

    allowed = {("dobot_adapter.py", "now = datetime.now(timezone.utc).timestamp()")}
    root = pathlib.Path(__file__).resolve().parent.parent
    pattern = re.compile(r"datetime\.(now|utcnow)\(")
    offenders = [
        f"{path.name}: {line.strip()}"
        for path in sorted(root.glob("*.py"))
        if path.name != "clock.py"
        for line in path.read_text(encoding="utf-8").splitlines()
        if pattern.search(line) and (path.name, line.strip()) not in allowed
    ]
    assert offenders == []


def test_from_system_moves_a_system_clock_reading_onto_the_anchored_clock():
    """The relay's scan stamps come from the system clock (ROS time on this
    host); a device 37 min slow must not file them 37 min early."""
    t = FakeTime(wall_s=SERVER_MS / 1000.0 - SKEW_S)
    c = clock.AnchoredClock(wall=t.wall, mono=t.mono)
    stamp = t.wall_s - 0.25  # a scan taken a quarter second ago
    assert c.from_system(stamp) == datetime.fromtimestamp(stamp, tz=timezone.utc)  # before a sync
    c.anchor(SERVER_MS / 1000.0, rtt_s=0.0)
    assert c.from_system(stamp).timestamp() == pytest.approx(SERVER_MS / 1000.0 - 0.25)
    # NTP steps the system clock right later: the offset shrinks with it.
    t.wall_s += SKEW_S
    assert c.from_system(t.wall_s - 0.25).timestamp() == pytest.approx(SERVER_MS / 1000.0 - 0.25)
