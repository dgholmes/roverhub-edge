"""main's wiring for surviving faults (trackers 2-05 and 2-07): the state is
restored before any command can arrive, children are supervised, a dead child
stops the walk that needed it, and systemd hears READY and the watchdog."""
import asyncio
import inspect

import main
from idle_monitor import IdleMonitor
from safety_manager import SafetyManager


def _source():
    return inspect.getsource(main.run)


def test_state_is_restored_before_the_robot_broker_or_commands():
    source = _source()
    # A prefix: the call also passes the idle timeout in use (0.0.47), which
    # has to be read before it (idle_setting.py).
    restore_at = source.index("open_bridge_state(config, safety, BRIDGE_BOOT_ID")
    assert source.index("idle_timeout = open_idle_timeout(") < restore_at
    assert restore_at < source.index("await adapter.connect()")
    assert restore_at < source.index("connection.connect()")
    assert restore_at < source.index("connection.subscribe_commands(on_command_bytes)")
    # And before anything wires a listener that could publish or persist.
    assert restore_at < source.index("safety.on_control_change = publish_state")


def test_a_restored_hold_primes_idle_and_commands_count_as_activity():
    source = _source()
    assert "idle.prime(restored.owner_idle_s)" in source
    record_at = source.index("idle.record_command()")
    note_at = source.index("loop.call_soon_threadsafe(state_persister.note_command)")
    assert record_at < note_at < source.index("asyncio.run_coroutine_threadsafe(sender.handle_command")


def test_ready_goes_out_after_the_links_start_and_before_the_loops():
    source = _source()
    ready_at = source.index("notifier.ready(")
    assert source.index("await joy_link.start()") < ready_at < source.index("await asyncio.gather(")
    assert source.index("connection.subscribe_commands(on_command_bytes)") < ready_at
    gather = source[source.index("await asyncio.gather("):source.index("finally:")]
    assert "notifier.run_watchdog(drive_stop)" in gather
    assert "supervisor.run(drive_stop) for supervisor in child_supervisors" in gather
    finally_part = source[source.index("finally:"):]
    assert "notifier.stopping()" in finally_part
    assert finally_part.index("await close_drive(drive, joy_link)") < finally_part.index(
        "state_persister.close")


def test_faulthandler_is_enabled_for_the_watchdogs_sigabrt():
    module = inspect.getsource(main)
    assert "faulthandler.enable()" in module[module.index('if __name__ == "__main__":'):]


def test_idle_prime_backdates_the_timer(make_config):
    class Clock:
        t = 1000.0

        def __call__(self):
            return self.t

    clock = Clock()
    idle = IdleMonitor(object(), make_config(idle_passive_timeout_s=300.0), clock=clock)
    idle.prime(250.0)
    assert idle._last_command_at == 750.0 and idle._fired is False
    idle.prime(-5.0)  # a negative age is now, never the future
    assert idle._last_command_at == 1000.0


async def test_idle_power_down_releases_a_restored_hold_on_time(make_config):
    """Restored 250 s into a 300 s window: released 50 s later, not 300."""
    class Clock:
        t = 0.0

        def __call__(self):
            return self.t

    class Adapter:
        def __init__(self):
            self.states = []

        async def get_sdk_state(self):
            return "walk"

        async def get_robot_config(self):
            return "quad"

        async def set_state(self, state, **_settle):
            self.states.append(state)

    clock, adapter = Clock(), Adapter()
    safety = SafetyManager(make_config())
    safety.restore(False, "operator-dev")
    idle = IdleMonitor(adapter, make_config(idle_passive_timeout_s=300.0), clock=clock,
                       on_release_control=safety.release_control)
    idle.prime(250.0)
    clock.t = 49.0
    assert await idle.check_once() is False and safety.control_owner == "operator-dev"
    clock.t = 51.0
    assert await idle.check_once() is True
    assert safety.control_owner is None and adapter.states == ["ready"]


# --- a dead child stops what depended on it ------------------------------------------


class _Nav:
    def __init__(self):
        self.stops = []

    async def stop(self, state, reason):
        self.stops.append((state, reason))


class _Drive:
    def __init__(self, channel):
        self.channel = channel
        self.stopped = 0

    async def stop(self):
        self.stopped += 1


async def test_a_dead_relay_ends_the_walk_with_the_links_reason():
    nav = _Nav()
    await main.make_nav_down_handler(nav)("nav relay exited (code -11)")
    assert nav.stops == [("refused", "nav_link: nav relay exited (code -11)")]


async def test_a_dead_joy_child_ends_the_walk_and_a_joy_drive():
    nav, drive = _Nav(), _Drive("joy")
    await main.make_joy_down_handler(drive, nav)("joy publisher exited (code -9)")
    assert nav.stops == [("refused", "joy_unusable: link unavailable: joy publisher exited (code -9)")]
    assert drive.stopped == 1


async def test_a_dead_joy_child_leaves_a_grpc_drive_alone():
    drive = _Drive("grpc")
    await main.make_joy_down_handler(drive, None)("joy publisher exited (code 1)")
    assert drive.stopped == 0


def test_one_supervisor_per_child(make_config):
    class Link:
        pass

    config = make_config(child_restart_backoff_min_s=2.0, child_restart_backoff_max_s=30.0)
    both = main.build_child_supervisors(config, Link(), Link(), _Drive(None), _Nav())
    assert [s.name for s in both] == ["joy publisher", "nav relay"]
    assert both[0].backoff_s(1) == 2.0 and both[0].backoff_s(10) == 30.0
    assert main.build_child_supervisors(config, None, None, _Drive(None), None) == []
    # A relay with no controller (nav refused at build) has nothing to supervise for.
    assert [s.name for s in main.build_child_supervisors(config, Link(), Link(), _Drive(None), None)] == [
        "joy publisher"]


async def test_a_real_walk_is_stopped_when_its_relay_dies_and_nav_comes_back(make_config):
    """End to end over the real links: a goal walking when the relay dies ends
    refused, and after the restart a new goal can start."""
    import test_child_supervisor as h
    import test_nav_link as nav_fakes
    from child_supervisor import ChildSupervisor
    from nav_link import NavLink

    spawner = h.Spawner(nav_fakes.FakeProcess)
    link = NavLink(spawner, clock=nav_fakes.Clock(), ready_timeout_s=1.0)
    ended = []

    class Nav:
        active = True

        async def stop(self, state, reason):
            if self.active:
                self.active = False
                ended.append((state, reason, link.available))

    nav = Nav()
    supervisor = ChildSupervisor("nav relay", link, backoff_min_s=0.01, backoff_max_s=0.02,
                                 poll_s=0.002, on_down=main.make_nav_down_handler(nav))
    stop = asyncio.Event()
    task = asyncio.create_task(supervisor.run(stop))
    await h.until(lambda: link.available)
    spawner.procs[0].die(-11)
    await h.until(lambda: ended and link.available)
    # Stopped while the link was still down, with the death's reason.
    assert ended == [("refused", "nav_link: nav relay exited (code -11)", False)]
    stop.set()
    await asyncio.wait_for(task, 1.0)
    await link.close()
