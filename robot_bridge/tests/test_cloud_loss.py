"""cloud_loss: what the bridge does when its broker link stays down (tracker 2-01).

The mission cases run through the bridge's real CommandSender, SafetyManager
and MissionExecutor (test_mission_integration.Bridge), with the stub robot
holding each LINE_WALK open until the test finishes it or cancel_motions()
cuts it. The link is a number the test sets: seconds since the drop, or None.
"""
import asyncio
import inspect

import pytest

import main
from cloud_loss import NAV_REASON, RUN_REASON, CloudLossPolicy
from config import BridgeConfig
from shared.schemas.commands import DRIVE_WATCHDOG_TIMEOUT_S
from test_mission_integration import OPERATOR, OWNER, Bridge, settle, walk


class Link:
    def __init__(self):
        self.down = None

    def __call__(self):
        return self.down


class FakeNav:
    def __init__(self, active=True):
        self.active = active
        self.stops = []

    async def stop(self, state, reason):
        self.stops.append((state, reason))
        self.active = False


def policy(b: Bridge, link: Link, *, enabled=True, nav=None, remote=lambda: False) -> CloudLossPolicy:
    return CloudLossPolicy(
        enabled=enabled, grace_s=10.0, safe_stop_s=30.0, disconnected_for=link,
        safety=b.safety, executor=b.executor, nav=nav, stop_all_motion=b.sender.stop_all_motion,
        adapter=b.adapter, remote_active=remote,
    )


async def at(p: CloudLossPolicy, link: Link, down):
    link.down = down
    await p.check_once()
    await settle()


# --- a running mission ----------------------------------------------------------


async def test_link_drop_grace_then_the_step_finishes_then_the_safe_stop(make_config):
    b = Bridge(make_config)
    link = Link()
    p = policy(b, link)
    await b.start(walk("a"), walk("b"))
    b.adapter.set_state_calls.clear()

    await at(p, link, 5.0)  # inside the grace: nothing
    assert p.phase == "down" and b.executor.executing and b.adapter.cancel_motions_calls == []

    await at(p, link, 10.0)  # the grace: no new step, the one in flight is NOT cut
    assert p.phase == "lost"
    assert b.adapter.cancel_motions_calls == []
    assert b.executor.active_run is not None

    b.adapter.finish_walk()  # step "a" finishes on its own
    await b.executor.wait_idle()
    assert b.ended() == ("aborted", RUN_REASON)
    assert len(b.adapter.line_walk_calls) == 1  # "b" never started
    assert b.safety.control_owner is None  # the run's own end let go of it
    assert b.adapter.set_state_calls == []  # still standing where "a" left it

    await at(p, link, 29.0)
    assert b.adapter.set_state_calls == []
    await at(p, link, 30.0)  # the safe stop: lie down, never passive
    assert p.phase == "stopped"
    assert b.adapter.set_state_calls == ["ready"]
    assert "passive" not in b.adapter.set_state_calls

    await at(p, link, 45.0)  # once
    assert b.adapter.set_state_calls == ["ready"]


async def test_a_step_still_running_at_the_safe_stop_is_cut_and_the_robot_laid_down(make_config):
    b = Bridge(make_config)
    link = Link()
    p = policy(b, link)
    await b.start(walk("a"), walk("b"))
    b.adapter.set_state_calls.clear()

    await at(p, link, 10.0)
    await at(p, link, 30.0)
    await b.executor.wait_idle()
    assert b.adapter.cancel_motions_calls  # the walk was cut
    # The gate's reason, not commandCancelled: the run says why it ended.
    assert b.ended() == ("aborted", RUN_REASON)
    assert b.adapter.set_state_calls == ["ready"]
    assert b.safety.control_owner is None
    assert len(b.adapter.line_walk_calls) == 1


async def test_both_thresholds_in_one_tick_still_end_the_run_cloud_lost(make_config):
    """A loop that was blocked past both: the grace's abort comes first, so the
    cut step still reads as cloudLost."""
    b = Bridge(make_config)
    link = Link()
    p = policy(b, link)
    await b.start(walk("a"))
    await at(p, link, 40.0)
    await b.executor.wait_idle()
    assert b.ended() == ("aborted", RUN_REASON)
    assert b.adapter.set_state_calls[-1] == "ready"


async def test_link_back_within_the_grace_changes_nothing(make_config):
    b = Bridge(make_config)
    link = Link()
    p = policy(b, link)
    await b.start(walk("a"), walk("b"))
    b.adapter.set_state_calls.clear()

    await at(p, link, 9.9)
    await at(p, link, None)
    assert p.phase == "up"
    # A second short outage starts its own grace from zero.
    await at(p, link, 3.0)
    await at(p, link, None)

    b.adapter.finish_walk()
    await settle()
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    assert b.ended() == ("completed", None)
    assert len(b.adapter.line_walk_calls) == 2
    assert b.adapter.cancel_motions_calls == [] and b.adapter.set_state_calls == []


async def test_link_back_between_grace_and_safe_stop_leaves_the_robot_standing(make_config):
    b = Bridge(make_config)
    link = Link()
    p = policy(b, link)
    await b.start(walk("a"), walk("b"))
    b.adapter.set_state_calls.clear()
    await at(p, link, 12.0)
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    await at(p, link, None)  # back: nothing resumes, nothing lies down
    assert p.phase == "up"
    await at(p, link, None)
    assert b.ended() == ("aborted", RUN_REASON)
    assert b.adapter.set_state_calls == []


async def test_a_paused_run_ends_cloud_lost_and_its_operator_is_released_at_the_safe_stop(make_config):
    b = Bridge(make_config)
    link = Link()
    p = policy(b, link)
    await b.start(walk("a"))
    await b.send("TAKE_CONTROL")
    assert b.executor.active_run.status == "paused"
    b.adapter.set_state_calls.clear()

    await at(p, link, 10.0)
    await b.executor.wait_idle()
    assert b.ended() == ("aborted", RUN_REASON)
    assert b.safety.control_owner == OPERATOR  # theirs until the safe stop
    await at(p, link, 30.0)
    assert b.adapter.set_state_calls == ["ready"]
    assert b.safety.control_owner is None


# --- an operator, idle or driving ---------------------------------------------------


async def test_an_operator_holding_control_keeps_it_through_the_grace_then_is_released(make_config):
    b = Bridge(make_config)
    link = Link()
    p = policy(b, link)
    await b.send("TAKE_CONTROL")
    assert b.safety.control_owner == OPERATOR
    b.adapter.set_state_calls.clear()
    cancels = list(b.adapter.cancel_motions_calls)

    await at(p, link, 10.0)
    # Nothing duplicated: a DRIVE has already braked on its own watchdog.
    assert b.adapter.cancel_motions_calls == cancels
    assert b.safety.control_owner == OPERATOR and b.adapter.set_state_calls == []

    await at(p, link, 30.0)
    assert b.adapter.set_state_calls == ["ready"]
    assert b.safety.control_owner is None


def test_drive_brakes_on_its_own_watchdog_well_inside_the_default_grace():
    """DRIVE needs nothing from the policy: velocity_driver and joy_driver
    brake/rest once DRIVE refreshes stop for DRIVE_WATCHDOG_TIMEOUT_S, which a
    lost uplink always causes (test_velocity_driver
    test_watchdog_loop_brakes_a_stale_drive_then_exits, test_joy_driver
    test_keepalive_loss_rests_then_goes_silent)."""
    defaults = BridgeConfig.__dataclass_fields__
    assert DRIVE_WATCHDOG_TIMEOUT_S < defaults["cloud_loss_grace_s"].default


@pytest.mark.parametrize("lying", ["ready", "stand_down", "passive"])
async def test_a_robot_already_down_is_never_stood_up_or_moved(make_config, lying):
    b = Bridge(make_config)
    link = Link()
    p = policy(b, link)
    await b.send("TAKE_CONTROL")
    b.adapter._sdk_state = lying
    b.adapter.set_state_calls.clear()
    await at(p, link, 30.0)
    assert b.adapter.set_state_calls == []
    assert b.safety.control_owner is None


async def test_an_unreadable_robot_is_not_moved_but_control_is_released(make_config):
    b = Bridge(make_config)
    link = Link()
    p = policy(b, link)
    await b.send("TAKE_CONTROL")
    b.adapter.set_state_calls.clear()
    b.adapter._raise_on_get_state = True
    await at(p, link, 30.0)
    assert b.adapter.set_state_calls == []
    assert b.safety.control_owner is None


async def test_the_handheld_remote_defers_the_safe_stop_until_it_goes_quiet(make_config):
    b = Bridge(make_config)
    link = Link()
    remote = {"on": True}
    p = policy(b, link, remote=lambda: remote["on"])
    await b.send("TAKE_CONTROL")
    b.adapter.set_state_calls.clear()
    await at(p, link, 30.0)
    await at(p, link, 31.0)
    assert b.adapter.set_state_calls == [] and b.safety.control_owner == OPERATOR
    remote["on"] = False
    await at(p, link, 31.5)
    assert b.adapter.set_state_calls == ["ready"] and b.safety.control_owner is None


# --- a nav goal, E-Stop, off ------------------------------------------------------------


async def test_a_nav_goal_walking_is_stopped_at_the_grace_not_before(make_config):
    b = Bridge(make_config)
    link = Link()
    nav = FakeNav()
    p = policy(b, link, nav=nav)
    await at(p, link, 9.0)
    assert nav.stops == []
    await at(p, link, 10.0)
    assert nav.stops == [("canceled", NAV_REASON)]


async def test_a_route_leg_is_stopped_after_the_run_is_ended_so_it_reads_cloud_lost(make_config):
    order = []
    b = Bridge(make_config)
    link = Link()

    class OrderedNav(FakeNav):
        async def stop(self, state, reason):
            order.append(("nav", b.executor.active_run.status if b.executor.active_run else None,
                          b.executor._run.gate.stopped if b.executor._run else None))
            await super().stop(state, reason)

    p = policy(b, link, nav=OrderedNav())
    await b.start(walk("a"))
    await at(p, link, 10.0)
    assert order and order[0][2] == (RUN_REASON, "aborted")  # the gate stopped first
    b.adapter.finish_walk()
    await b.executor.wait_idle()


async def test_estop_latched_nothing_happens(make_config):
    b = Bridge(make_config)
    link = Link()
    nav = FakeNav()
    p = policy(b, link, nav=nav)
    await b.send("TAKE_CONTROL")
    b.safety.trigger_estop()
    b.adapter.set_state_calls.clear()
    cancels = list(b.adapter.cancel_motions_calls)
    await at(p, link, 10.0)
    await at(p, link, 60.0)
    assert nav.stops == []
    assert b.adapter.set_state_calls == [] and b.adapter.cancel_motions_calls == cancels
    assert b.safety.control_owner == OPERATOR


async def test_off_does_nothing_at_all(make_config):
    b = Bridge(make_config)
    link = Link()
    nav = FakeNav()
    p = policy(b, link, enabled=False, nav=nav)
    await b.start(walk("a"))
    b.adapter.set_state_calls.clear()
    await at(p, link, 600.0)
    assert nav.stops == [] and b.adapter.set_state_calls == []
    assert b.executor.executing and b.safety.control_owner == OWNER
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    assert b.ended() == ("completed", None)


async def test_run_survives_a_failing_check_and_stops_on_the_event():
    calls = []

    def boom():
        calls.append(1)
        raise RuntimeError("boom")

    p = CloudLossPolicy(enabled=True, grace_s=1.0, safe_stop_s=2.0, disconnected_for=boom,
                        safety=None, executor=None, nav=None, stop_all_motion=None, adapter=None,
                        tick_s=0.001)
    stop = asyncio.Event()
    task = asyncio.ensure_future(p.run(stop))
    while len(calls) < 3:
        await asyncio.sleep(0.001)
    stop.set()
    await asyncio.wait_for(task, 1.0)


# --- config and wiring ----------------------------------------------------------------


def test_config_defaults_and_env(monkeypatch, make_config):
    config = make_config()
    assert (config.cloud_loss_policy, config.cloud_loss_grace_s, config.cloud_loss_safe_stop_s) == (
        "on", 10.0, 30.0)
    monkeypatch.setenv("CLOUD_LOSS_POLICY", " OFF ")
    monkeypatch.setenv("CLOUD_LOSS_GRACE_S", "5")
    monkeypatch.setenv("CLOUD_LOSS_SAFE_STOP_S", "20")
    env = BridgeConfig.from_env()
    assert (env.cloud_loss_policy, env.cloud_loss_grace_s, env.cloud_loss_safe_stop_s) == ("off", 5.0, 20.0)


@pytest.mark.parametrize("over", [
    dict(cloud_loss_policy="of"),  # a typo must not turn a safety rule off
    dict(cloud_loss_grace_s=0.0),
    dict(cloud_loss_grace_s=40.0, cloud_loss_safe_stop_s=30.0),
    dict(cloud_loss_safe_stop_s=float("inf")),
])
def test_config_refuses_a_bad_setting(make_config, over):
    with pytest.raises(ValueError, match="CLOUD_LOSS"):
        make_config(**over)


def test_main_builds_the_policy_reading_the_remote_from_the_joy_driver(make_config):
    class Joy:
        def remote_active(self):
            return True

    class Drive:
        joy = Joy()

    class Conn:
        def disconnected_for(self):
            return None

    class Sender:
        async def stop_all_motion(self, reason, nav_reason=None):
            pass

    p = main.build_cloud_loss_policy(make_config(), Conn(), None, None, None, Sender(), None, Drive())
    assert p._remote_active() is True
    Drive.joy = None
    p = main.build_cloud_loss_policy(make_config(cloud_loss_policy="off"), Conn(), None, None, None,
                                     Sender(), None, Drive())
    assert p._remote_active() is False and p._enabled is False


def test_run_starts_the_policy_and_sends_a_fresh_heartbeat_on_every_reconnect():
    source = inspect.getsource(main.run)
    assert "cloud_loss.run(drive_stop)" in source
    connected = source[source.index("def on_cloud_connected"):source.index("heartbeat_tasks: set")]
    assert "spawn_heartbeat()" in connected
    # The listener that calls it is added after `heartbeat` exists.
    assert source.index("heartbeat = HeartbeatSender(") < source.index(
        "connection.add_connect_listener(")
