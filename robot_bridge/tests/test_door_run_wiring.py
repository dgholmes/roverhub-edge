"""Door prompts (0.0.43): START_MISSION's `doors` and `voice_lines` reach the
nav controller and the voice lines, and are let go at the run's end."""
import pytest

from command_sender import CommandSender
from mission_executor import BridgeExecutorHost
from nav_doors import Door
from safety_manager import SafetyManager
from test_command_sender import _command, _FakeExecutor, _start_params, _StubAdapter
from test_mission_executor import Harness, settle
from voice_lines import VoiceLines

CLIP = "a" * 64
DOOR = {"door_id": "d1", "label": "Lab door", "floor": 0,
        "polygon": [[4.0, -1.0], [4.6, -1.0], [4.6, 1.0], [4.0, 1.0]]}


class _KwExecutor(_FakeExecutor):
    """An executor that takes the door prompt keywords."""

    def __init__(self):
        super().__init__()
        self.extras = []

    async def start(self, run_id, steps, max_duration_s, doors=(), voice_lines=None):
        self.extras.append((doors, voice_lines))
        await super().start(run_id, steps, max_duration_s)


def _sender(make_config):
    acks = []
    sender = CommandSender(_StubAdapter(), SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)
    return sender, acks


# --- command_sender ----------------------------------------------------------


@pytest.mark.asyncio
async def test_start_mission_passes_doors_and_voice_lines(make_config):
    sender, acks = _sender(make_config)
    executor = _KwExecutor()
    sender.attach_mission_executor(executor)

    await sender.handle_command(_command("START_MISSION", params=_start_params(
        doors=[DOOR], voice_lines={"door_ask": CLIP}, something_new=1)))

    assert acks[-1].current_stage == "execution_completed"
    (doors, voice), = executor.extras
    assert doors == (Door("d1", "Lab door", 0, ((4.0, -1.0), (4.6, -1.0), (4.6, 1.0), (4.0, 1.0))),)
    assert voice == {"door_ask": CLIP}


@pytest.mark.asyncio
async def test_bad_doors_still_start_the_run_without_them(make_config):
    sender, acks = _sender(make_config)
    executor = _FakeExecutor()          # takes no keywords: none are sent
    sender.attach_mission_executor(executor)

    await sender.handle_command(_command("START_MISSION", params=_start_params(
        doors="not a list", voice_lines="nor this")))

    assert acks[-1].current_stage == "execution_completed"
    assert len(executor.started) == 1


@pytest.mark.asyncio
async def test_a_run_without_doors_sends_no_keywords(make_config):
    sender, acks = _sender(make_config)
    executor = _FakeExecutor()
    sender.attach_mission_executor(executor)

    await sender.handle_command(_command("START_MISSION", params=_start_params()))

    assert acks[-1].current_stage == "execution_completed"


def test_the_sender_has_voice_lines(make_config):
    sender, _ = _sender(make_config)
    assert isinstance(sender.voice_lines, VoiceLines)


# --- mission_executor --------------------------------------------------------


class _ExtrasHost:
    def __init__(self):
        self.extras = []
        self.ended = 0

    def run_extras(self, doors, voice_lines):
        self.extras.append((doors, voice_lines))

    def end_run_extras(self):
        self.ended += 1


@pytest.mark.asyncio
async def test_the_executor_hands_the_extras_to_its_host_and_lets_go_at_the_end():
    h = Harness()
    extras = _ExtrasHost()
    h.host.run_extras = extras.run_extras
    h.host.end_run_extras = extras.end_run_extras
    h.host.blocking.add("a")
    door = Door("d1", "Lab door", 0, ((0.0, 0.0), (1.0, 0.0), (1.0, 1.0)))
    steps = _steps("a")

    await h.ex.start("run-1", steps, None, doors=(door,), voice_lines={"door_ask": CLIP})
    await settle()
    assert extras.extras == [((door,), {"door_ask": CLIP})] and extras.ended == 0

    h.ex.door_event("asked", "Lab door")
    h.ex.door_event("through", "Lab door")
    h.ex.door_event("gave_up", "Lab door")
    alerts = [e.message for e in h.events if e.kind == "alert"]
    assert alerts == ["Asked at Lab door", "Through Lab door", "Lab door stayed shut, rerouting"]

    h.host.finish("a")
    await settle()
    assert extras.ended == 1


@pytest.mark.asyncio
async def test_a_host_without_extras_still_runs_and_door_events_without_a_run_are_dropped():
    h = Harness()
    h.ex.door_event("asked", "Lab door")           # no run: nothing
    await h.ex.start("run-1", _steps("a"), None, doors=(), voice_lines=None)
    await settle()
    assert h.ended() == ("completed", None)
    assert [e for e in h.events if e.kind == "alert"] == []


def _steps(*labels):
    from shared.schemas.missions import CommandStep
    return [CommandStep(kind="command", blockId=f"b-{lbl}", label=lbl, type="SET_OBSTACLE_AVOIDANCE",
                        params={"enabled": True}) for lbl in labels]


# --- BridgeExecutorHost ------------------------------------------------------


class _Nav:
    def __init__(self):
        self.doors = []

    def set_run_doors(self, doors):
        self.doors.append(tuple(doors))


class _Voice:
    def __init__(self):
        self.calls = []

    def prefetch(self, clips):
        self.calls.append(("prefetch", clips))

    def stop(self):
        self.calls.append(("stop",))

    def clear(self):
        self.calls.append(("clear",))


class _Sender:
    def __init__(self):
        self.voice_lines = _Voice()


def test_the_bridge_host_gives_the_nav_its_doors_and_the_voice_its_clips():
    nav, sender = _Nav(), _Sender()
    host = BridgeExecutorHost(sender, safety=None, robot_view=lambda: None, adapter=None, nav=nav)
    door = Door("d1", "Lab door", 0, ((0.0, 0.0), (1.0, 0.0), (1.0, 1.0)))

    host.run_extras((door,), {"door_ask": CLIP})
    assert nav.doors == [(door,)] and sender.voice_lines.calls == [("prefetch", {"door_ask": CLIP})]

    host.end_run_extras()
    assert nav.doors[-1] == ()
    assert sender.voice_lines.calls[1:] == [("stop",), ("clear",)]


def test_the_bridge_host_without_nav_or_voice_does_nothing():
    host = BridgeExecutorHost(object(), safety=None, robot_view=lambda: None, adapter=None)
    host.run_extras((), None)
    host.end_run_extras()


# --- settings and main --------------------------------------------------------


def test_door_settings_from_the_environment(monkeypatch):
    from config import BridgeConfig

    for name in ("NAV_DOOR_WAIT_S", "NAV_DOOR_REASK_S", "NAV_DOOR_LOOKAHEAD_M"):
        monkeypatch.delenv(name, raising=False)
    config = BridgeConfig.from_env()
    assert (config.nav_door_wait_s, config.nav_door_reask_s, config.nav_door_lookahead_m) == (45.0, 20.0, 1.5)
    monkeypatch.setenv("NAV_DOOR_WAIT_S", "0")
    monkeypatch.setenv("NAV_DOOR_LOOKAHEAD_M", "2.5")
    config = BridgeConfig.from_env()
    assert config.nav_door_wait_s == 0.0 and config.nav_door_lookahead_m == 2.5


@pytest.mark.parametrize("name,value", [("NAV_DOOR_WAIT_S", "-1"), ("NAV_DOOR_WAIT_S", "301"),
                                        ("NAV_DOOR_REASK_S", "nan"), ("NAV_DOOR_LOOKAHEAD_M", "0.1")])
def test_door_settings_out_of_range_refuse_to_start(monkeypatch, name, value):
    from config import BridgeConfig

    monkeypatch.setenv(name, value)
    with pytest.raises(ValueError, match=name):
        BridgeConfig.from_env()


def test_main_gives_the_controller_the_door_settings():
    import inspect

    import main

    source = inspect.getsource(main.build_nav_controller)
    for name in ("door_wait_s=config.nav_door_wait_s", "door_reask_s=config.nav_door_reask_s",
                 "door_lookahead_m=config.nav_door_lookahead_m"):
        assert name in source


def test_the_cloud_loss_policy_stops_the_door_line(make_config):
    import main

    class Conn:
        def disconnected_for(self):
            return None

    class Sender:
        def __init__(self):
            self.voice_lines = _Voice()

        async def stop_all_motion(self, reason, nav_reason=None):
            pass

    class Drive:
        joy = None

    sender = Sender()
    p = main.build_cloud_loss_policy(make_config(), Conn(), None, None, None, sender, None, Drive())
    p._stop_speech()
    assert sender.voice_lines.calls == [("stop",)]
