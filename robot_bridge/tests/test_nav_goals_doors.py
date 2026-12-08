"""Door prompts on a mission leg (nav_goals.py DOOR PROMPTS, schema 0.0.43):
hold short of a shut door, ask, wait, walk on and thank; give up into the
leg's usual reroute; the stuck backstop; "excuse me"; and every stop ending
the wait. The rig is test_nav_stuck's (a real NavLink over a fake child, the
real supervisor, controller, sender and safety manager, on a fake clock); the
fake child also answers the static route_options and doorway lines."""
import asyncio
import json

import nav_doors
from cloud_loss import CloudLossPolicy
from nav_doors import parse_doors
from test_command_sender import CANCEL, DRIVE_STOP, NAV_MAP
from test_nav_stuck import _pose, _rig, _sent, until
from shared.schemas.commands import NavGotoParams

OWNER = "mission:r1"
# The leg walks (0, 0) -> (8, 0); the door spans x 3.6..4.4.
STATIC = {"id": "A", "points": [[0.0, 0.0], [8.0, 0.0]], "length_m": 8.0, "end": [8.0, 0.0]}
DOOR = {"door_id": "d1", "label": "Lab door", "floor": 0,
        "polygon": [[3.6, -0.6], [4.4, -0.6], [4.4, 0.6], [3.6, 0.6]]}


class FakeVoice:
    def __init__(self):
        self.said = []
        self.stops = 0

    async def say(self, key, *, wait_s=0.0):
        self.said.append((key, wait_s))
        return True

    def stop(self):
        self.stops += 1


class _Executor:  # the run is active and not paused
    active_run = None
    lying_down = False
    has_run = True

    def step_may_dispatch(self, owner):
        return owner == OWNER

    def abort(self, reason, result="aborted"):
        self.aborted = reason

    def pause_for_estop(self):
        self.paused = True


async def _door_rig(make_config, doorway="clear", doors=(DOOR,), **kwargs):
    rig = await _rig(make_config, policy="ask", **kwargs)
    rig.voice = FakeVoice()
    rig.nav.set_voice(rig.voice)
    rig.nav.set_run_doors(parse_doors(list(doors)))
    rig.events = []
    rig.nav.on_door_event = lambda kind, label: rig.events.append((kind, label))
    rig.doorway = doorway
    rig.safety.acquire_control(OWNER)
    rig.sender.attach_mission_executor(_Executor())
    inner = rig.proc.stdin.write  # logs, and answers a stuck walk's route_options

    def answering(data):
        sent = json.loads(data)
        if "route_options" in sent and sent["route_options"].get("static"):
            saved, rig.options_answer = rig.options_answer, None
            try:
                inner(data)
            finally:
                rig.options_answer = saved
            rig.proc.say({"route_options_result": {"id": sent["route_options"]["id"], "routes": [STATIC],
                                                   "nearest": None, "back": None, "reason": None,
                                                   "notes": [], "ms": 3}})
        elif "doorway" in sent:
            inner(data)
            rig.proc.say({"doorway_result": {"id": sent["doorway"]["id"], "state": rig.doorway, "reason": None}})
        else:
            inner(data)

    rig.proc.stdin.write = answering
    return rig


async def _leg(rig, goal_id="leg-1"):
    before = len(rig.goals())
    goal = NavGotoParams(x_m=8.0, y_m=0.0, map_id=NAV_MAP, floor_id="f1")
    task = asyncio.ensure_future(rig.nav.start(goal_id, goal, owner=OWNER))
    await until(lambda: len(rig.goals()) > before or task.done(), "the leg sent")
    await rig.answer("accepted")
    await task
    await until(lambda: rig.nav._door_watch is None or rig.nav._door_watch.planned, "the door plan")


async def _at(rig, x, seconds=0.0):
    rig.clock.t += seconds
    _pose(rig, x, 0.0)
    rig.proc.say({"scans": {"lidar": 0.0, "front": 0.0, "back": 0.0, "t": 0.0}})
    for _ in range(5):
        await asyncio.sleep(0)
    await rig.nav.check_once()
    for _ in range(10):
        await asyncio.sleep(0)


def _doorways(rig):
    return _sent(rig, "doorway")


async def _hold_at_door(rig):
    """Walk up to the door with it shut: the leg holds."""
    await _leg(rig)
    assert [c.door.door_id for c in rig.nav._door_watch.crossings] == ["d1"]
    await _at(rig, 2.0)                       # 1.6 m short: nothing asked
    assert _doorways(rig) == []
    await _at(rig, 2.3)                       # inside the lookahead: asked
    assert len(_doorways(rig)) == 1
    await _at(rig, 2.3, 0.1)                  # the answer: blocked
    assert rig.nav.door_waiting


# --- the happy path ------------------------------------------------------------------------------


async def test_hold_ask_clear_resume_and_thanks(make_config):
    rig = await _door_rig(make_config, doorway="blocked")
    await _hold_at_door(rig)
    static = [r for r in _sent(rig, "route_options") if r.get("static")]
    assert len(static) == 1 and static[0]["goal"] == [8.0, 0.0]
    status = rig.nav.status
    assert status.state == "active" and status.door_wait.door_id == "d1"
    assert status.door_wait.label == "Lab door" and status.door_wait.asks == 1
    assert not rig.sup.armed and DRIVE_STOP in rig.log
    await until(lambda: CANCEL in rig.log, "the Nav2 goal cancelled")
    assert rig.voice.said == [("door_ask", 3.0)] and rig.events == [("asked", "Lab door")]
    # Nav2's word on the cancelled goal is not the leg's end.
    await rig.answer("canceled")
    assert rig.nav.status.state == "active" and rig.nav.door_waiting

    rig.doorway = "clear"
    await _at(rig, 2.3, 1.0)                  # asks (clear)
    await _at(rig, 2.3, 1.0)                  # one clear read; asks again
    assert rig.nav.door_waiting
    await _at(rig, 2.3, 1.0)                  # two in a row: resume
    assert not rig.nav.door_waiting
    assert len(rig.goals()) == 2 and rig.goals()[-1]["x"] == 8.0
    assert rig.nav.status.door_wait is None and rig.nav.status.state == "active"
    await rig.answer("accepted")
    await until(lambda: rig.sup.armed, "armed again")
    assert rig.nav._alternatives == 0

    await _at(rig, 3.0, 1.0)                  # 0.7 m on: not yet
    assert [k for k, _ in rig.voice.said] == ["door_ask"]
    await _at(rig, 3.5, 1.0)                  # 1.2 m less to go: thanks
    assert [k for k, _ in rig.voice.said] == ["door_ask", "door_thanks"]
    assert rig.events[-1] == ("through", "Lab door")
    await _at(rig, 6.0, 1.0)
    assert [k for k, _ in rig.voice.said].count("door_thanks") == 1
    await rig.answer("succeeded")
    assert rig.nav.status.state == "succeeded"


async def test_a_reask_at_20_s_then_give_up_at_45_s_into_auto(make_config):
    rig = await _door_rig(make_config, doorway="blocked")
    await _hold_at_door(rig)
    for _ in range(19):
        await _at(rig, 2.3, 1.0)
    assert [k for k, _ in rig.voice.said] == ["door_ask"]
    await _at(rig, 2.3, 1.0)                  # 20 s
    assert [k for k, _ in rig.voice.said] == ["door_ask", "door_ask"]
    assert rig.nav.status.door_wait.asks == 2
    for _ in range(24):
        await _at(rig, 2.3, 1.0)
    assert rig.nav.door_waiting
    await _at(rig, 2.3, 1.0)                  # 45 s
    assert not rig.nav.door_waiting
    await until(lambda: _sent(rig, "follow"), "option A walked")
    assert rig.events[-1] == ("gave_up", "Lab door")
    stuck_requests = [r for r in _sent(rig, "route_options") if not r.get("static")]
    assert len(stuck_requests) == 1
    assert "excuse_me" not in [k for k, _ in rig.voice.said]
    assert rig.nav.status.door_wait is None


# --- the backstop and "excuse me" --------------------------------------------------------------


async def test_stuck_near_a_door_waits_there_instead_of_auto(make_config):
    rig = await _door_rig(make_config, doorway="clear")
    await _leg(rig)
    await _at(rig, 3.2)                       # asked, clear: walks on
    await _at(rig, 3.2, 1.0)
    assert not rig.nav.door_waiting
    await rig.answer("aborted")               # stuck at the door
    await until(lambda: rig.nav.door_waiting, "the door wait")
    assert rig.nav.status.state == "active"
    assert [r for r in _sent(rig, "route_options") if not r.get("static")] == []
    assert [k for k, _ in rig.voice.said] == ["door_ask"]


async def test_stuck_away_from_a_door_says_excuse_me_then_auto(make_config):
    rig = await _door_rig(make_config)
    await _leg(rig)
    await _at(rig, 0.5)
    await rig.answer("aborted")
    await until(lambda: _sent(rig, "follow"), "option A walked")
    assert [k for k, _ in rig.voice.said] == ["excuse_me"]
    assert not rig.nav.door_waiting


async def test_excuse_me_at_most_once_in_30_s_across_legs(make_config):
    rig = await _door_rig(make_config, doors=())
    await _leg(rig)
    await rig.answer("aborted")
    await until(lambda: _sent(rig, "follow"))
    await rig.answer("accepted")
    await until(lambda: rig.sup.armed)
    await _at(rig, 0.0, 10.0)
    await rig.answer("aborted")               # stuck again, 10 s later: ends
    await until(lambda: rig.nav.status.state == "aborted")
    await rig.nav._drain_tails()
    await _at(rig, 0.0, 10.0)
    await _leg(rig, "leg-2")
    await rig.answer("aborted")               # 20 s after the first
    await until(lambda: len(_sent(rig, "follow")) == 2)
    assert [k for k, _ in rig.voice.said] == ["excuse_me"]
    await rig.answer("accepted")
    await until(lambda: rig.sup.armed)
    await _at(rig, 0.0, 11.0)
    await rig.answer("aborted")               # 31 s after the first
    await until(lambda: rig.nav.status.state == "aborted")
    assert [k for k, _ in rig.voice.said] == ["excuse_me", "excuse_me"]


async def test_no_doors_still_says_excuse_me_but_never_waits(make_config):
    rig = await _door_rig(make_config, doors=(), doorway="blocked")
    await _leg(rig)
    await _at(rig, 3.0)
    assert _doorways(rig) == [] and not rig.nav.door_waiting
    assert [r for r in _sent(rig, "route_options") if r.get("static")] == []


# --- stops end the wait ----------------------------------------------------------------------------


async def test_e_stop_during_the_wait_stops_speech_and_resends_nothing(make_config):
    rig = await _door_rig(make_config, doorway="blocked")
    await _hold_at_door(rig)
    stops = rig.voice.stops
    await rig.send("ESTOP", "operator-1", None, "estop-1")
    assert not rig.nav.door_waiting
    assert rig.voice.stops > stops
    assert rig.nav.status.door_wait is None and rig.nav.status.state == "canceled"
    rig.doorway = "clear"
    for _ in range(4):
        await _at(rig, 2.3, 1.0)
    assert len(rig.goals()) == 1


async def test_taking_control_during_the_wait_ends_it(make_config):
    rig = await _door_rig(make_config, doorway="blocked")
    await _hold_at_door(rig)
    tail = rig.nav.halt("canceled", "operator_took_control")
    await tail
    assert not rig.nav.door_waiting and rig.nav.status.door_wait is None
    rig.doorway = "clear"
    for _ in range(4):
        await _at(rig, 2.3, 1.0)
    assert len(rig.goals()) == 1


async def test_cloud_loss_during_the_wait_ends_it(make_config):
    rig = await _door_rig(make_config, doorway="blocked")
    await _hold_at_door(rig)
    executor = _Executor()
    stopped_speech = []
    policy = CloudLossPolicy(
        enabled=True, grace_s=10.0, safe_stop_s=30.0, disconnected_for=lambda: 12.0, safety=rig.safety,
        executor=executor, nav=rig.nav, stop_all_motion=rig.sender.stop_all_motion, adapter=rig.adapter,
        stop_speech=lambda: stopped_speech.append(1))
    await policy.check_once()
    assert not rig.nav.door_waiting
    assert rig.nav.status.state == "canceled" and rig.nav.status.door_wait is None
    assert stopped_speech == [1] and rig.voice.stops >= 1
    rig.doorway = "clear"
    for _ in range(4):
        await _at(rig, 2.3, 1.0)
    assert len(rig.goals()) == 1


# --- detour, settings, an older shared/ --------------------------------------------------------------


async def test_a_plan_round_the_door_counts_as_blocked(make_config):
    rig = await _door_rig(make_config, doorway="clear")
    await _leg(rig)
    seq = rig.link.goal_seq
    rig.proc.say({"nav_path": {"goal": seq, "t": 1.0, "points": [[0, 0], [3, 0], [3, 3], [5, 3], [5, 0], [8, 0]],
                               "length_m": 14.0, "failed": False}})
    await _at(rig, 0.0)
    assert rig.nav.door_waiting and rig.nav.status.door_wait.door_id == "d1"


async def test_a_wait_of_zero_turns_door_prompts_off(make_config):
    rig = await _door_rig(make_config, doorway="blocked")
    rig.nav._door_wait_s = 0.0
    await _leg(rig)
    await _at(rig, 3.0)
    assert _doorways(rig) == [] and not rig.nav.door_waiting
    await rig.answer("aborted")
    await until(lambda: _sent(rig, "follow"))
    assert rig.voice.said == []


async def test_a_tap_goal_never_waits_at_a_door(make_config):
    rig = await _door_rig(make_config, doorway="blocked")
    rig.safety.release_control()
    await rig.goto("tap-1", x_m=8.0, y_m=0.0)
    await _at(rig, 3.0)
    assert _doorways(rig) == [] and not rig.nav.door_waiting


async def test_an_older_shared_has_no_door_behaviour(make_config, monkeypatch):
    monkeypatch.setattr(nav_doors, "load_door_schema", lambda: None)
    rig = await _door_rig(make_config, doorway="blocked")
    await _leg(rig)
    await _at(rig, 3.0)
    assert _doorways(rig) == [] and not rig.nav.door_waiting
    await rig.answer("aborted")
    await until(lambda: _sent(rig, "follow"))
    assert rig.voice.said == []
    assert rig.nav.status.door_wait is None

