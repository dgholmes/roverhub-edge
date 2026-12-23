"""Door prompts on a mission leg (nav_goals.py DOOR PROMPTS, schema 0.0.43):
hold short of a shut door, ask, wait, walk on and thank; give up into the
leg's usual reroute; the stuck backstop; "excuse me"; and every stop ending
the wait. The rig is test_nav_stuck's (a real NavLink over a fake child, the
real supervisor, controller, sender and safety manager, on a fake clock); the
fake child also answers the static route_options and doorway lines."""
import asyncio
import json

import nav_doors
import pytest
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
        self.playing = key
        return True

    playing = None

    def stop(self):
        self.stops += 1
        self.playing = None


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


async def _door_rig(make_config, doorway="clear", doors=(DOOR,), static=STATIC, **kwargs):
    rig = await _rig(make_config, policy="ask", **kwargs)
    rig.static = static
    rig.hold_static = False     # True: the static plan waits for release_static()
    rig.static_pending = []
    rig.voice = FakeVoice()
    rig.nav.set_voice(rig.voice)
    rig.people = [1.5]          # one person, 1.5 m ahead (Greeter.people_distances)
    rig.nav.people_distances = lambda: rig.people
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
            if rig.hold_static:
                rig.static_pending.append(sent["route_options"]["id"])
            else:
                _answer_static(rig, sent["route_options"]["id"])
        elif "doorway" in sent:
            inner(data)
            rig.proc.say({"doorway_result": {"id": sent["doorway"]["id"], "state": rig.doorway, "reason": None}})
        else:
            inner(data)

    rig.proc.stdin.write = answering
    return rig


def _answer_static(rig, request_id):
    rig.proc.say({"route_options_result": {"id": request_id, "routes": [rig.static],
                                           "nearest": None, "back": None, "reason": None,
                                           "notes": [], "ms": 3}})


async def _leg(rig, goal_id="leg-1", x=8.0, wait_plan=True):
    before = len(rig.goals())
    goal = NavGotoParams(x_m=x, y_m=0.0, map_id=NAV_MAP, floor_id="f1")
    task = asyncio.ensure_future(rig.nav.start(goal_id, goal, owner=OWNER))
    await until(lambda: len(rig.goals()) > before or task.done(), "the leg sent")
    await rig.answer("accepted")
    await task
    if wait_plan:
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


@pytest.mark.parametrize("people, spoken", [
    ([1.5], True),
    ([None], True),        # seen, too close for a distance (feet out of the frame)
    ([6.0, 2.0], True),
    ([], False),           # looking, and nobody there
    ([6.0], False),        # somebody far off is not in the way
    (None, False),         # detection off or silent: it cannot know, so it does not ask
])
async def test_excuse_me_needs_a_person_seen_near(make_config, people, spoken):
    # 2026-12-23: a stuck walk said it to an empty room, at every stuck goal.
    rig = await _door_rig(make_config)
    rig.people = people
    await _leg(rig)
    await _at(rig, 0.5)
    await rig.answer("aborted")
    await until(lambda: _sent(rig, "follow"), "option A walked either way")
    assert [k for k, _ in rig.voice.said] == (["excuse_me"] if spoken else [])


async def test_excuse_me_is_silent_when_nothing_tells_it_about_people(make_config):
    rig = await _door_rig(make_config)
    rig.nav.people_distances = None

    await _leg(rig)
    await _at(rig, 0.5)
    await rig.answer("aborted")
    await until(lambda: _sent(rig, "follow"))
    assert rig.voice.said == []


async def test_a_failing_people_reading_is_silent_and_the_walk_goes_on(make_config):
    rig = await _door_rig(make_config)

    def broken():
        raise RuntimeError("no feed")

    rig.nav.people_distances = broken
    await _leg(rig)
    await _at(rig, 0.5)
    await rig.answer("aborted")
    await until(lambda: _sent(rig, "follow"))
    assert rig.voice.said == []


async def test_a_silent_stuck_does_not_use_up_the_30_s(make_config):
    rig = await _door_rig(make_config, doors=())
    rig.people = []
    await _leg(rig)
    await rig.answer("aborted")
    await until(lambda: _sent(rig, "follow"))
    await rig.answer("accepted")
    await until(lambda: rig.sup.armed)
    await _at(rig, 0.0, 10.0)
    rig.people = [1.0]
    await rig.answer("aborted")
    await until(lambda: rig.nav.status.state == "aborted")
    assert [k for k, _ in rig.voice.said] == ["excuse_me"]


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
    # Kept on the terminal status, as `stuck` is (spec 4.5).
    assert rig.nav.status.state == "canceled" and rig.nav.status.door_wait.door_id == "d1"
    rig.doorway = "clear"
    for _ in range(4):
        await _at(rig, 2.3, 1.0)
    assert len(rig.goals()) == 1


async def test_taking_control_during_the_wait_ends_it(make_config):
    rig = await _door_rig(make_config, doorway="blocked")
    await _hold_at_door(rig)
    tail = rig.nav.halt("canceled", "operator_took_control")
    await tail
    assert not rig.nav.door_waiting and rig.nav.status.door_wait.door_id == "d1"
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
    assert rig.nav.status.state == "canceled" and rig.nav.status.door_wait.door_id == "d1"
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
    await _at(rig, 0.0)                       # 3.6 m short: walks on
    assert not rig.nav.door_waiting
    await _at(rig, 2.3, 1.0)                  # inside the lookahead
    assert rig.nav.door_waiting and rig.nav.status.door_wait.door_id == "d1"


DOOR_FAR = {"door_id": "d9", "label": "Far door", "floor": 0,
            "polygon": [[20.0, -0.6], [20.8, -0.6], [20.8, 0.6], [20.0, 0.6]]}
STATIC_LONG = {"id": "A", "points": [[0.0, 0.0], [30.0, 0.0]], "length_m": 30.0, "end": [30.0, 0.0]}


async def test_a_detour_round_a_door_20_m_away_asks_only_on_reaching_it(make_config):
    rig = await _door_rig(make_config, doorway="clear", doors=(DOOR_FAR,), static=STATIC_LONG)
    await _leg(rig, x=30.0)
    seq = rig.link.goal_seq
    rig.proc.say({"nav_path": {"goal": seq, "t": 1.0,
                               "points": [[0, 0], [19, 0], [19, 4], [22, 4], [22, 0], [30, 0]],
                               "length_m": 38.0, "failed": False}})
    await _at(rig, 0.0)
    assert not rig.nav.door_waiting and rig.voice.said == []
    await _at(rig, 18.0, 5.0)                 # 2 m short: still walking
    assert not rig.nav.door_waiting and rig.voice.said == []
    await _at(rig, 18.7, 1.0)                 # 1.3 m short: asks
    assert rig.nav.door_waiting and rig.nav.status.door_wait.door_id == "d9"
    assert [k for k, _ in rig.voice.said] == ["door_ask"]


async def test_unknown_answers_during_a_wait_never_resume_it(make_config):
    rig = await _door_rig(make_config, doorway="blocked")
    await _hold_at_door(rig)
    rig.doorway = "unknown"
    for _ in range(44):
        await _at(rig, 2.3, 1.0)
        assert rig.nav.door_waiting
    await _at(rig, 2.3, 1.0)                  # 45 s
    assert not rig.nav.door_waiting
    assert rig.events[-1] == ("gave_up", "Lab door")
    assert len(rig.goals()) == 1


async def test_e_stop_after_an_arrival_stops_the_thanks(make_config):
    rig = await _door_rig(make_config, doorway="blocked")
    rig.sender.voice_lines = rig.voice
    await _hold_at_door(rig)
    rig.doorway = "clear"
    for _ in range(3):
        await _at(rig, 2.3, 1.0)
    await rig.answer("accepted")
    await until(lambda: rig.sup.armed, "armed again")
    await _at(rig, 3.5, 1.0)
    await rig.answer("succeeded")
    assert rig.nav.status.state == "succeeded" and rig.voice.playing == "door_thanks"
    await rig.send("ESTOP", "operator-1", None, "estop-1")
    assert rig.voice.playing is None


async def test_an_e_stop_before_the_resume_hands_over_sends_nothing(make_config):
    rig = await _door_rig(make_config, doorway="blocked")
    await _hold_at_door(rig)
    original = rig.nav._door_resume

    def resume_then_estop(hold):
        original(hold)
        # What command_sender's ESTOP does before its first await.
        rig.safety.trigger_estop()
        rig.nav.halt("canceled", "estop", cancel=False)

    rig.nav._door_resume = resume_then_estop
    rig.doorway = "clear"
    for _ in range(3):
        await _at(rig, 2.3, 1.0)
    for _ in range(20):
        await asyncio.sleep(0)
    assert rig.nav.status.state == "canceled"
    assert len(rig.goals()) == 1


DOOR_2 = {"door_id": "d2", "label": "Store door", "floor": 0,
          "polygon": [[6.0, -0.6], [6.8, -0.6], [6.8, 0.6], [6.0, 0.6]]}


async def test_a_static_plan_landing_after_a_backstop_resume_is_still_used(make_config):
    rig = await _door_rig(make_config, doorway="clear", doors=(DOOR, DOOR_2))
    rig.hold_static = True
    await _leg(rig, wait_plan=False)
    await until(lambda: rig.static_pending, "the static plan asked")
    _pose(rig, 3.2, 0.0)
    await rig.answer("aborted")               # stuck at the door, no plan yet
    await until(lambda: rig.nav.door_waiting, "the door wait")
    for _ in range(3):
        await _at(rig, 3.2, 1.0)              # ask, clear, clear: resume
    assert not rig.nav.door_waiting
    await rig.answer("accepted")
    _answer_static(rig, rig.static_pending[0])
    await until(lambda: rig.nav._door_watch.planned, "the plan applied")
    assert [c.door.door_id for c in rig.nav._door_watch.crossings] == ["d1", "d2"]
    await until(lambda: rig.sup.armed, "armed again")
    rig.doorway = "blocked"
    await _at(rig, 5.0, 1.0)                  # 1 m short of the store door: asked
    await _at(rig, 5.0, 0.1)
    assert rig.nav.door_waiting and rig.nav.status.door_wait.door_id == "d2"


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



# --- a leg with a drawn path (0.0.42 meets 0.0.43) -----------------------------------------------


async def test_a_drawn_path_leg_plans_its_doors_along_the_drawn_line(make_config):
    """A leg that follows a drawn path walks that line, not Nav2's plan, so its
    doors are the ones on the drawn line -- and the static planner is not asked.
    The drawn line detours through y = 3, where the only door is; the straight
    static plan (y = 0) would cross none."""
    side_door = {"door_id": "d2", "label": "Side door", "floor": 0,
                 "polygon": [[3.6, 2.4], [4.4, 2.4], [4.4, 3.6], [3.6, 3.6]]}
    rig = await _door_rig(make_config, doors=(side_door,))
    _pose(rig, 0.0, 0.0)
    drawn = [(2.0, 3.0), (6.0, 3.0)]
    goal = NavGotoParams(x_m=8.0, y_m=0.0, map_id=NAV_MAP, floor_id="f1", path=drawn)
    task = asyncio.ensure_future(rig.nav.start("leg-drawn", goal, owner=OWNER, path=drawn))
    await until(lambda: _sent(rig, "follow") or task.done(), "the drawn leg sent")
    await rig.answer("accepted")
    await task
    await until(lambda: rig.nav._door_watch is not None and rig.nav._door_watch.planned, "the door plan")
    assert [c.door.door_id for c in rig.nav._door_watch.crossings] == ["d2"]
    assert not [s for s in _sent(rig, "route_options") if s.get("static")]
