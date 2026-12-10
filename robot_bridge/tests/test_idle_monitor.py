import pytest

from idle_monitor import IdleMonitor


class _FakeAdapter:
    def __init__(self, sdk_state="wheel_loco", robot_type="wheel", raise_on_read=False):
        self.sdk_state = sdk_state
        self.robot_type = robot_type
        self.raise_on_read = raise_on_read
        self.set_state_calls = []

    async def get_sdk_state(self):
        if self.raise_on_read:
            raise RuntimeError("not connected")
        return self.sdk_state

    async def get_robot_config(self):
        return self.robot_type

    async def set_state(self, target, **_settle):
        self.set_state_calls.append(target)
        self.sdk_state = target


class _Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


def _monitor(make_config, adapter, clock, timeout=300.0, **kwargs):
    return IdleMonitor(
        adapter, make_config(idle_passive_timeout_s=timeout), clock=clock, **kwargs,
    )


@pytest.mark.asyncio
async def test_does_nothing_before_the_timeout(make_config):
    adapter, clock = _FakeAdapter(), _Clock()
    monitor = _monitor(make_config, adapter, clock)
    monitor.record_command()
    clock.advance(299.0)
    assert await monitor.check_once() is False
    assert adapter.set_state_calls == []


@pytest.mark.asyncio
async def test_lowers_to_ready_and_never_to_passive(make_config):
    """`ready` is a slow controlled lie-down with the motors still on. `passive`
    is the robot's E-Stop state and the SDK cannot leave it (2026-10-26), so an
    idle power-down that went there stranded the robot."""
    adapter, clock = _FakeAdapter(), _Clock()
    monitor = _monitor(make_config, adapter, clock)
    monitor.record_command()
    clock.advance(301.0)
    assert await monitor.check_once() is True
    assert adapter.set_state_calls == ["ready"]


@pytest.mark.asyncio
async def test_uses_the_same_chain_on_quad(make_config):
    adapter, clock = _FakeAdapter(sdk_state="walk", robot_type="quad"), _Clock()
    monitor = _monitor(make_config, adapter, clock)
    monitor.record_command()
    clock.advance(301.0)
    assert await monitor.check_once() is True
    assert adapter.set_state_calls == ["ready"]


@pytest.mark.asyncio
async def test_emits_a_warning_event_on_the_operator_timeline(make_config):
    events = []
    adapter, clock = _FakeAdapter(), _Clock()
    monitor = _monitor(make_config, adapter, clock, on_event=events.append)
    monitor.record_command()
    clock.advance(301.0)
    await monitor.check_once()
    assert len(events) == 1
    assert events[0].severity == "warning"
    assert events[0].source == "edge"
    assert "de-energised" in events[0].message


@pytest.mark.asyncio
async def test_recording_a_command_rearms_the_timer(make_config):
    adapter, clock = _FakeAdapter(), _Clock()
    monitor = _monitor(make_config, adapter, clock)
    monitor.record_command()
    clock.advance(299.0)
    monitor.record_command()
    clock.advance(2.0)
    assert await monitor.check_once() is False
    assert adapter.set_state_calls == []


@pytest.mark.asyncio
@pytest.mark.parametrize("sdk_state", ["stand_down", "ready", "passive"])
async def test_no_op_when_the_robot_is_already_down(make_config, sdk_state):
    adapter, clock = _FakeAdapter(sdk_state=sdk_state), _Clock()
    monitor = _monitor(make_config, adapter, clock)
    monitor.record_command()
    clock.advance(301.0)
    assert await monitor.check_once() is False
    assert adapter.set_state_calls == []


@pytest.mark.asyncio
async def test_no_op_while_estop_is_active(make_config):
    """E-Stop already halted the robot, and `passive` is E-Stop's own target."""
    adapter, clock = _FakeAdapter(), _Clock()
    monitor = _monitor(make_config, adapter, clock, estop_active_provider=lambda: True)
    monitor.record_command()
    clock.advance(301.0)
    assert await monitor.check_once() is False
    assert adapter.set_state_calls == []


@pytest.mark.asyncio
async def test_under_the_latch_idle_still_ends_a_paused_run_without_touching_the_robot(make_config):
    """2026-12-10: an E-Stopped run nobody released (a scheduled run, nobody
    there) used to stay paused for good -- idle did nothing under the latch
    and the run's cap counts running time only. Idle now ends it, once per
    idle period, and still never reads or moves the robot."""
    ended = []
    adapter, clock = _FakeAdapter(sdk_state="passive"), _Clock()
    adapter.raise_on_read = True  # the robot is never even asked
    monitor = _monitor(make_config, adapter, clock, estop_active_provider=lambda: True,
                       on_idle_while_down=lambda: ended.append("idle"))
    monitor.record_command()  # the ESTOP itself
    clock.advance(299.0)
    assert await monitor.check_once() is False
    assert ended == []
    clock.advance(2.0)
    assert await monitor.check_once() is False
    assert ended == ["idle"]
    assert adapter.set_state_calls == []
    clock.advance(301.0)
    await monitor.check_once()
    assert ended == ["idle"]  # once per idle period


@pytest.mark.asyncio
async def test_under_the_latch_with_idle_off_nothing_ends_the_run(make_config):
    """IDLE_PASSIVE_TIMEOUT_S=0 (rover-jetson) turns this off too: an
    E-Stop-paused run then waits for a person, however long."""
    ended = []
    adapter, clock = _FakeAdapter(sdk_state="passive"), _Clock()
    monitor = _monitor(make_config, adapter, clock, timeout=0.0, estop_active_provider=lambda: True,
                       on_idle_while_down=lambda: ended.append("idle"))
    clock.advance(10_000.0)
    assert await monitor.check_once() is False
    assert ended == []


@pytest.mark.asyncio
async def test_no_op_while_a_mission_is_running(make_config):
    adapter, clock = _FakeAdapter(), _Clock()
    monitor = _monitor(make_config, adapter, clock, mission_active_provider=lambda: True)
    monitor.record_command()
    clock.advance(301.0)
    assert await monitor.check_once() is False
    assert adapter.set_state_calls == []


@pytest.mark.asyncio
async def test_zero_timeout_disables_the_monitor(make_config):
    adapter, clock = _FakeAdapter(), _Clock()
    monitor = _monitor(make_config, adapter, clock, timeout=0.0)
    monitor.record_command()
    clock.advance(100_000.0)
    assert await monitor.check_once() is False
    assert adapter.set_state_calls == []


@pytest.mark.asyncio
async def test_does_not_repeat_after_powering_down(make_config):
    adapter, clock = _FakeAdapter(), _Clock()
    monitor = _monitor(make_config, adapter, clock)
    monitor.record_command()
    clock.advance(301.0)
    await monitor.check_once()
    adapter.set_state_calls.clear()
    clock.advance(301.0)
    assert await monitor.check_once() is False
    assert adapter.set_state_calls == []


@pytest.mark.asyncio
async def test_a_failed_state_read_skips_the_tick_without_firing(make_config):
    """A transient gRPC failure must not consume the one-shot, or a genuinely
    idle robot would never power down."""
    adapter, clock = _FakeAdapter(raise_on_read=True), _Clock()
    monitor = _monitor(make_config, adapter, clock)
    monitor.record_command()
    clock.advance(301.0)
    assert await monitor.check_once() is False
    assert adapter.set_state_calls == []

    adapter.raise_on_read = False
    assert await monitor.check_once() is True
    assert adapter.set_state_calls == ["ready"]


@pytest.mark.asyncio
async def test_recovers_and_fires_again_after_a_later_idle_period(make_config):
    adapter, clock = _FakeAdapter(), _Clock()
    monitor = _monitor(make_config, adapter, clock)
    monitor.record_command()
    clock.advance(301.0)
    assert await monitor.check_once() is True

    # Operator comes back, stands the robot up, then goes idle again.
    adapter.sdk_state = "wheel_loco"
    adapter.set_state_calls.clear()
    monitor.record_command()
    clock.advance(301.0)
    assert await monitor.check_once() is True
    assert adapter.set_state_calls == ["ready"]


# --- ownership release on idle power-down (2026-08-12 audit F5) ---------------


@pytest.mark.asyncio
async def test_idle_power_down_releases_control(make_config):
    """An operator who closes the tab must not lock the robot to themselves
    forever. Edge-side ownership makes that failure possible for the first time,
    so the same timer that de-energises the robot also hands control back."""
    released = []
    clock = _Clock()
    adapter = _FakeAdapter(sdk_state="wheel_loco")
    monitor = IdleMonitor(
        adapter, make_config(idle_passive_timeout_s=300.0), clock=clock,
        on_release_control=lambda: released.append(True),
    )
    clock.advance(301.0)

    assert await monitor.check_once() is True
    assert released == [True]


@pytest.mark.asyncio
async def test_control_is_not_released_when_the_robot_was_already_down(make_config):
    """Nothing happened, so nothing should be taken away -- an operator holding
    control of an already-passive robot keeps it."""
    released = []
    clock = _Clock()
    adapter = _FakeAdapter(sdk_state="passive")
    monitor = IdleMonitor(
        adapter, make_config(idle_passive_timeout_s=300.0), clock=clock,
        on_release_control=lambda: released.append(True),
    )
    clock.advance(301.0)

    assert await monitor.check_once() is False
    assert released == []


@pytest.mark.asyncio
async def test_idle_power_down_skipped_while_executing(make_config):
    """A program's `wait 4 min` is not the robot being idle (spec section 6.2).
    Wired as main.py wires it (make_idle_mission_active): the executor's
    `executing` suspends the timer, and once the run is paused the normal
    timer applies, counted from the pause."""
    from main import make_idle_mission_active
    from test_mission_integration import OPERATOR, Bridge, walk

    b = Bridge(make_config)
    await b.start(walk("a"))
    assert b.executor.executing

    adapter, clock = _FakeAdapter(sdk_state="walk", robot_type="quad"), _Clock()
    released = []
    monitor = _monitor(
        make_config, adapter, clock,
        mission_active_provider=make_idle_mission_active(b.safety, b.executor),
        on_release_control=lambda: released.append(True),
    )
    clock.advance(301.0)
    assert await monitor.check_once() is False
    assert adapter.set_state_calls == [] and released == []

    # Paused: the operator holds control, and the normal timer applies.
    await b.send("TAKE_CONTROL", OPERATOR)
    assert not b.executor.executing
    assert await monitor.check_once() is False
    clock.advance(301.0)
    assert await monitor.check_once() is True
    assert adapter.set_state_calls == ["ready"]


@pytest.mark.asyncio
async def test_a_run_longer_than_the_timeout_does_not_end_with_the_robot_lowered(make_config):
    """Mission steps never call record_command(), so a run longer than the
    timeout must still count as activity: the robot is left where the program
    left it (spec 6.5), and lowered only after a full timeout of real
    idleness after the run."""
    from main import make_idle_mission_active
    from test_mission_integration import Bridge, settle, walk

    b = Bridge(make_config)
    await b.start(walk("a"))
    adapter, clock = _FakeAdapter(sdk_state="walk", robot_type="quad"), _Clock()
    monitor = _monitor(
        make_config, adapter, clock,
        mission_active_provider=make_idle_mission_active(b.safety, b.executor),
    )
    for _ in range(10):  # a 50-minute run, checked as the loop would
        clock.advance(301.0)
        assert await monitor.check_once() is False

    b.adapter.finish_walk()
    await settle()
    await b.executor.wait_idle()
    assert b.executor.active_run is None

    assert await monitor.check_once() is False
    clock.advance(299.0)
    assert await monitor.check_once() is False
    assert adapter.set_state_calls == []
    clock.advance(2.0)
    assert await monitor.check_once() is True
    assert adapter.set_state_calls == ["ready"]


@pytest.mark.asyncio
async def test_mission_activity_rearms_a_monitor_that_already_fired(make_config):
    adapter, clock = _FakeAdapter(), _Clock()
    active = {"value": False}
    monitor = _monitor(make_config, adapter, clock, mission_active_provider=lambda: active["value"])
    clock.advance(301.0)
    assert await monitor.check_once() is True
    active["value"] = True
    adapter.sdk_state = "wheel_loco"  # the mission stood it back up
    assert await monitor.check_once() is False
    active["value"] = False
    clock.advance(301.0)
    assert await monitor.check_once() is True
    assert adapter.set_state_calls == ["ready", "ready"]


@pytest.mark.asyncio
@pytest.mark.parametrize("sdk_state", ["stand_down", "ready", "passive"])
async def test_idle_timeout_with_the_robot_already_down_reports_it(make_config, sdk_state):
    """A run left paused after a release without resume_run (final review C2)
    must still end when idle elapses. A wheel robot's release lands in `ready`,
    which is already down, so the power-down branch never runs: the timeout is
    reported separately, once, and control is still not taken away."""
    released, idle_down = [], []
    clock = _Clock()
    adapter = _FakeAdapter(sdk_state=sdk_state)
    monitor = IdleMonitor(
        adapter, make_config(idle_passive_timeout_s=300.0), clock=clock,
        on_release_control=lambda: released.append(True),
        on_idle_while_down=lambda: idle_down.append(True),
    )
    clock.advance(301.0)

    assert await monitor.check_once() is False
    assert await monitor.check_once() is False
    assert idle_down == [True] and released == []
    assert adapter.set_state_calls == []
