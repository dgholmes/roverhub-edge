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
from test_mission_integration import OPERATOR, OWNER, RUN, Bridge, settle, walk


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


def policy(b: Bridge, link: Link, *, enabled=True, nav=None, remote=lambda: False,
           finish_step=False, step_max_s=300.0) -> CloudLossPolicy:
    """`finish_step` False (CLOUD_LOSS_FINISH_STEP=false) is the behaviour
    before 2026-12-14, which the tests written then pin; the default is on
    (the finish-step tests below)."""
    return CloudLossPolicy(
        enabled=enabled, grace_s=10.0, safe_stop_s=30.0, disconnected_for=link,
        safety=b.safety, executor=b.executor, nav=nav, stop_all_motion=b.sender.stop_all_motion,
        adapter=b.adapter, remote_active=remote, finish_step=finish_step, step_max_s=step_max_s,
        stairs_on_flight=b.sender.stairs_on_flight,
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


# --- CLOUD_LOSS_FINISH_STEP (2026-12-14): the step finishes, the run pauses ---------------


def finishing(b: Bridge, link: Link, **kw) -> CloudLossPolicy:
    return policy(b, link, finish_step=True, **kw)


async def resume(b: Bridge):
    return await b.send("RESUME", params={"run_id": RUN})


async def test_finish_step_link_back_mid_step_the_run_carries_on(make_config):
    b = Bridge(make_config)
    link = Link()
    p = finishing(b, link)
    await b.start(walk("a"), walk("b"))
    b.adapter.set_state_calls.clear()

    await at(p, link, 10.0)
    await at(p, link, 25.0)
    assert p.phase == "lost" and b.executor.executing
    await at(p, link, None)  # back while "a" still walks
    b.adapter.finish_walk()
    await settle()
    assert len(b.adapter.line_walk_calls) == 2  # "b" started: nothing happened
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    assert b.ended() == ("completed", None)
    assert b.adapter.cancel_motions_calls == [] and b.adapter.set_state_calls == []
    assert "paused" not in b.kinds()


async def test_finish_step_link_still_down_at_the_step_end_pauses_then_lies_down_30s_later(make_config):
    b = Bridge(make_config)
    link = Link()
    p = finishing(b, link)
    await b.start(walk("a"), walk("b"))
    b.adapter.set_state_calls.clear()

    await at(p, link, 10.0)
    await at(p, link, 31.0)  # past the old safe stop, the step still in flight: untouched
    assert b.adapter.cancel_motions_calls == [] and b.adapter.set_state_calls == []
    assert b.safety.control_owner == OWNER

    b.adapter.finish_walk()  # "a" ends, the link still down
    await settle()
    run = b.executor.active_run
    assert (run.status, run.paused_for, run.pause_reason) == ("paused", "blocked", NAV_REASON)
    assert len(b.adapter.line_walk_calls) == 1  # "b" never started
    assert b.safety.control_owner is None  # handed back, standing
    assert "ready" not in b.adapter.set_state_calls

    await at(p, link, 40.0)  # the policy sees the pause: the 30 s count starts here
    await at(p, link, 69.0)
    assert "ready" not in b.adapter.set_state_calls
    await at(p, link, 70.0)
    assert b.adapter.set_state_calls[-1] == "ready" and p.phase == "stopped"
    assert b.executor.active_run.status == "paused"  # still the run's: nobody ended it

    await at(p, link, None)  # back: nothing resumes by itself
    await settle()
    assert b.executor.active_run.status == "paused" and len(b.adapter.line_walk_calls) == 1
    resumed = await resume(b)  # the operator's Resume: stands up, "b" walks
    assert resumed.current_stage == "execution_completed", resumed.failure_reason
    await settle()
    assert len(b.adapter.line_walk_calls) == 2 and b.adapter.line_walk_calls  # "b", not "a" again
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    assert b.ended() == ("completed", None)


async def test_finish_step_the_runs_own_nav_goal_walks_on_and_a_tap_to_walk_stops(make_config):
    b = Bridge(make_config)
    link = Link()
    own = FakeNav()
    own.owner = OWNER
    p = finishing(b, link, nav=own)
    await b.start(walk("a"))
    await at(p, link, 10.0)
    assert own.stops == []

    other = Bridge(make_config)
    tap = FakeNav()
    tap.owner = "nav:goal-1"
    q = finishing(other, Link(), nav=tap)
    q._disconnected_for = link
    await at(q, link, 10.0)  # no run: a tap-to-walk is stopped as before
    assert tap.stops == [("canceled", NAV_REASON)]
    b.adapter.finish_walk()
    await b.executor.wait_idle()


async def test_finish_step_a_step_past_the_cap_is_paused_cut_and_redone_on_resume(make_config):
    b = Bridge(make_config)
    link = Link()
    p = finishing(b, link, step_max_s=60.0)
    await b.start(walk("a"), walk("b"))
    b.adapter.set_state_calls.clear()
    await at(p, link, 10.0)
    await at(p, link, 59.0)
    assert b.adapter.cancel_motions_calls == []
    await at(p, link, 60.0)
    assert b.adapter.cancel_motions_calls  # cut
    run = b.executor.active_run
    assert (run.status, run.paused_for) == ("paused", "blocked")
    assert b.adapter.set_state_calls[-1] == "ready" and b.safety.control_owner is None
    await at(p, link, None)
    resumed = await resume(b)
    assert resumed.current_stage == "execution_completed", resumed.failure_reason
    await settle()
    assert len(b.adapter.line_walk_calls) == 2  # "a" redone
    b.adapter.finish_walk()
    await settle()
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    assert b.ended() == ("completed", None)


async def test_finish_step_a_blocked_pause_survives_the_next_drop(make_config):
    """The policy's own pause (or any blocked pause) is not ended by the next
    outage: it lies down at the safe stop and waits for Resume."""
    b = Bridge(make_config)
    link = Link()
    p = finishing(b, link)
    await b.start(walk("a"), walk("b"))
    await at(p, link, 10.0)
    b.adapter.finish_walk()
    await settle()
    assert b.executor.active_run.paused_for == "blocked"
    await at(p, link, None)
    await at(p, link, 10.0)  # the next drop, still paused
    await at(p, link, 30.0)
    assert b.executor.active_run.status == "paused" and "run_ended" not in b.kinds()
    assert b.adapter.set_state_calls[-1] == "ready"


async def test_finish_step_an_operators_pause_still_ends_cloud_lost(make_config):
    b = Bridge(make_config)
    link = Link()
    p = finishing(b, link)
    await b.start(walk("a"))
    await b.send("TAKE_CONTROL")
    await at(p, link, 10.0)
    await b.executor.wait_idle()
    assert b.ended() == ("aborted", RUN_REASON)


async def test_finish_step_an_operator_holding_control_is_released_at_the_safe_stop(make_config):
    b = Bridge(make_config)
    link = Link()
    p = finishing(b, link)
    await b.send("TAKE_CONTROL")
    b.adapter.set_state_calls.clear()
    await at(p, link, 10.0)
    await at(p, link, 30.0)
    assert b.adapter.set_state_calls == ["ready"] and b.safety.control_owner is None


# --- NEVER ON A FLIGHT: a Stairs step is never cut by the cloud-loss policy -------------------


class FlightTraversal:
    """A Stairs step on a flight until the test lets it reach level ground."""

    def __init__(self):
        self.on_flight = False
        self.engaged = False
        self.left_on_flight = False
        self.started = asyncio.Event()
        self.release = asyncio.Event()
        self.settles = []

    def unsupported_reason(self, robot_type):
        return None

    async def traverse(self, plan):
        self.engaged = self.on_flight = True
        self.started.set()
        await self.release.wait()
        self.engaged = self.on_flight = False

    async def stop_and_settle(self, trigger, timeout_s=None):
        self.settles.append(trigger)
        return not self.on_flight

    def request_stop(self, trigger):
        self.settles.append(trigger)


@pytest.mark.parametrize("finish_step", [True, False])
async def test_a_stairs_step_on_a_flight_is_never_cut_or_laid_down(make_config, finish_step):
    from test_stairs_missions import STAIRS, bridge

    trav = FlightTraversal()
    b = await bridge(make_config, trav)
    b.rig.sender.attach_stairs(trav)
    stops = []

    async def stop_all_motion(reason, nav_reason=None):
        stops.append((reason, trav.on_flight))
        await b.rig.sender.stop_all_motion(reason, nav_reason=nav_reason)

    link = Link()
    p = CloudLossPolicy(enabled=True, grace_s=10.0, safe_stop_s=30.0, disconnected_for=link,
                        safety=b.rig.safety, executor=b.executor, nav=b.rig.nav, stop_all_motion=stop_all_motion,
                        adapter=b.rig.adapter, finish_step=finish_step, step_max_s=60.0,
                        stairs_on_flight=b.rig.sender.stairs_on_flight)
    wait_step = {"kind": "wait", "blockId": "w", "label": "Wait", "seconds": 0.01}
    started = await b.start([STAIRS, wait_step])
    assert started.current_stage == "execution_completed", started.failure_reason
    await asyncio.wait_for(trav.started.wait(), 3)
    b.rig.adapter.set_state_calls.clear()

    for down in (5.0, 10.0, 30.0, 40.0, 61.0, 300.0):  # past the grace, the safe stop and the cap
        await at(p, link, down)
        assert stops == [] and trav.settles == []
        assert b.rig.adapter.set_state_calls == [], down
    assert p.phase == "lost"

    trav.release.set()  # level ground at the top
    await settle()
    if finish_step:
        run = b.executor.active_run
        assert (run.status, run.paused_for, run.pause_reason) == ("paused", "blocked", NAV_REASON)
        await at(p, link, 301.0)  # the pause, seen: the count starts
        assert "ready" not in b.rig.adapter.set_state_calls
        await at(p, link, 331.0)
    else:
        assert await b.ended() == ("aborted", RUN_REASON)
        await at(p, link, 301.0)
    assert b.rig.adapter.set_state_calls[-1] == "ready"  # off the flight: the safe stop
    assert all(not on for _reason, on in stops)


def test_finish_step_config_defaults_and_env(monkeypatch, make_config):
    config = make_config()
    assert (config.cloud_loss_finish_step, config.cloud_loss_step_max_s) == (True, 300.0)
    monkeypatch.setenv("CLOUD_LOSS_FINISH_STEP", " False ")
    monkeypatch.setenv("CLOUD_LOSS_STEP_MAX_S", "120")
    env = BridgeConfig.from_env()
    assert (env.cloud_loss_finish_step, env.cloud_loss_step_max_s) == (False, 120.0)
    p = CloudLossPolicy.from_config(env, disconnected_for=lambda: None, safety=None, executor=None, nav=None,
                                    stop_all_motion=None, adapter=None)
    assert (p._finish_step, p._step_max_s) == (False, 120.0)


@pytest.mark.parametrize("over", [
    dict(cloud_loss_finish_step="yes"),
    dict(cloud_loss_step_max_s=20.0),  # under the safe stop
    dict(cloud_loss_step_max_s=float("nan")),
])
def test_finish_step_config_refuses_a_bad_setting(make_config, over):
    with pytest.raises(ValueError, match="CLOUD_LOSS"):
        make_config(**over)
