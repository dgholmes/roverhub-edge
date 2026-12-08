"""Greeter mode (schema 0.0.36, waves 0.0.38; greeter.py, greeter_setting.py).

SET_GREETER persists the whole setting on the device and a restart never
turns it on by itself. The watcher greets someone who walks up within
trigger_distance_m for 0.5 s, or stands still facing the robot within
facing_distance_m for 2 s; dances only when everyone is at least
dance_min_distance_m away; keeps its cooldowns; and is blocked, saying why,
whenever anything is in doubt. A fake clock throughout.
"""
from __future__ import annotations

import asyncio
import importlib.util
import json
import math
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

import greeter_setting
from command_sender import CommandSender
from greeter import (
    GREETED_GONE_S,
    OPERATOR_QUIET_S,
    WAVE_AFTER_GREET_S,
    WAVE_REPEAT_S,
    CameraModel,
    Greeter,
    GreeterInputs,
    PeopleFrame,
    Person,
    distance_estimate,
    face_visible,
    is_waving,
    parse_feed,
    raised_wrists,
    wave_direction_changes,
)
from safety_manager import SafetyManager
from shared.schemas.commands import Command
from shared.schemas.greeter import GreeterStatus, SetGreeterParams
from tests.test_greet import GreetAdapter, Sleeps

CAMERA = CameraModel()
PEOPLE_FEED = Path(__file__).resolve().parents[2] / "perception" / "people_feed.py"


def box_at(distance_m: float, x: float = 0.4, w: float = 0.1, camera: CameraModel = CAMERA):
    """A person whose feet are at `distance_m` on a flat floor, head cut off
    by the top of the frame (as a knee-high camera sees an adult)."""
    below = math.atan(camera.height_m / distance_m) - math.radians(camera.pitch_deg)
    bottom = 0.5 + math.tan(below) / (2.0 * camera.half_tan)
    return (x, 0.0, w, bottom)


FACE = [(0.0, 0.0, 0.0)] * 17


def facing_keypoints(bbox):
    x, y, w, h = bbox
    points = list(FACE)
    points[0] = (x + w / 2, y + 0.05, 0.9)
    points[1] = (x + w / 2 - 0.01, y + 0.04, 0.9)
    points[2] = (x + w / 2 + 0.01, y + 0.04, 0.9)
    return points


class Clock:
    def __init__(self, t: float = 1000.0) -> None:
        self.t = t

    def __call__(self) -> float:
        return self.t


class Wall:
    def __init__(self) -> None:
        self.at = datetime(2026, 11, 26, 3, 0, tzinfo=timezone.utc)

    def __call__(self) -> datetime:
        return self.at


def idle_inputs(**over) -> GreeterInputs:
    base = dict(estop=False, control_owner=None, mission_run=False, sdk_state="balance_stand", link_up=True,
                fallen=False, battery_percent=80.0)
    base.update(over)
    return GreeterInputs(**base)


class Rig:
    def __init__(self, setting=None, **inputs) -> None:
        self.clock = Clock()
        self.wall = Wall()
        self.inputs = idle_inputs(**inputs)
        self.sent: list = []
        self.result = None           # what send_greet answers: None = completed
        self.changes = 0
        self.greeting = False
        self.release = asyncio.Event()
        self.release.set()
        self.greeter = Greeter(
            self._send, lambda: self.inputs,
            setting=setting if setting is not None else SetGreeterParams(enabled=True, clip_id="hello"),
            clock=self.clock, wall=self.wall, greeting_active=lambda: self.greeting,
            on_change=self._changed,
        )

    async def _send(self, params):
        self.sent.append(params)
        await self.release.wait()
        return self.result

    def _changed(self):
        self.changes += 1

    def frame(self, *people, source="perc-a"):
        self.greeter.on_frame(PeopleFrame(self.clock.t, source, "front", list(people)))

    def walk(self, seconds, *people, step=0.1, source="perc-a"):
        """Frames every `step` s for `seconds`, ticking each time; returns
        what fired."""
        fired = []
        end = self.clock.t + seconds
        while self.clock.t < end - 1e-9:
            self.clock.t += step
            self.frame(*people, source=source)
            what = self.greeter.tick()
            if what is not None:
                fired.append(what)
        return fired


def person(track="t1", distance=2.5, x=0.4, facing=False):
    bbox = box_at(distance, x=x)
    return Person(track, bbox, 0.9, facing_keypoints(bbox) if facing else None)


async def _settle():
    for _ in range(5):
        await asyncio.sleep(0)


# ---- distance and facing -----------------------------------------------------------


def test_box_distance_from_the_feet():
    d, source = distance_estimate(person(distance=2.0), CAMERA)
    assert source == "box_ground" and d == pytest.approx(2.0, rel=1e-3)


def test_box_distance_from_the_height_when_whole():
    # Whole person, feet hidden behind a box edge at the bottom: height only.
    h_frac = CAMERA.person_height_m / (3.0 * 2 * CAMERA.half_tan)
    whole = Person("t", (0.4, 0.3, 0.1, h_frac), 0.9)
    d, _source = distance_estimate(whole, CAMERA)
    assert d is not None and d <= 3.0 + 1e-6


def test_no_usable_box_is_no_distance():
    # Cut off at the top and the bottom: neither estimate holds.
    d, source = distance_estimate(Person("t", (0.3, 0.0, 0.4, 1.0), 0.9), CAMERA)
    assert d is None and source is None


def test_depth_wins_when_the_bridge_has_it():
    d, source = distance_estimate(person(distance=2.0), CAMERA, depth_lookup=lambda u, v: 1.1)
    assert (d, source) == (1.1, "depth")
    # No depth for that pixel: back to the box.
    d, source = distance_estimate(person(distance=2.0), CAMERA, depth_lookup=lambda u, v: None)
    assert source == "box_ground"


def test_face_needs_the_nose_and_both_eyes():
    p = person(facing=True)
    assert face_visible(p)
    no_eye = list(p.keypoints)
    no_eye[2] = (no_eye[2][0], no_eye[2][1], 0.1)
    assert not face_visible(Person("t", p.bbox, 0.9, no_eye))
    assert not face_visible(person(facing=False))


# ---- the feed ---------------------------------------------------------------------


def _load_people_feed():
    spec = importlib.util.spec_from_file_location("perception_people_feed", PEOPLE_FEED)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_perceptions_datagram_is_what_the_bridge_reads():
    feed = _load_people_feed()

    class Det:
        track_id, bbox, confidence = "t7", (0.1, 0.2, 0.3, 0.4), 0.88
        keypoints = [(0.2, 0.25, 0.9)] * 17

    data = feed.encode("src1", 5000.0, "front", [Det()])
    frame = parse_feed(data, received_at=12.0, wall_now=5000.5)
    assert frame is not None and frame.source == "src1" and frame.camera == "front"
    (p,) = frame.people
    assert p.track_id == "t7" and p.bbox == pytest.approx((0.1, 0.2, 0.3, 0.4)) and len(p.keypoints) == 17
    # Nobody seen is still a frame.
    assert parse_feed(feed.encode("src1", 5000.0, "front", []), 1.0, 5000.0).people == []


@pytest.mark.parametrize("payload", [
    b"not json", b'{"v": 2, "at": 1, "people": []}', b'{"v": 1, "people": []}',
    b'{"v": 1, "at": 1, "people": [{"track_id": "t", "bbox": [0, 0, "x", 1]}]}',
    b'{"v": 1, "at": 1, "people": [{"track_id": "t", "bbox": [0, 0, NaN, 1]}]}',
])
def test_malformed_datagrams_are_dropped(payload):
    assert parse_feed(payload, 1.0, 1.0) is None


def test_an_old_frame_is_dropped():
    data = json.dumps({"v": 1, "at": 100.0, "source": "s", "camera": "front", "people": []}).encode()
    assert parse_feed(data, 1.0, wall_now=103.0) is None
    assert parse_feed(data, 1.0, wall_now=101.0) is not None


# ---- the decision -----------------------------------------------------------------


async def test_walks_up_and_is_greeted_with_the_dance():
    rig = Rig()
    assert rig.walk(0.4, person(distance=2.5)) == []      # not yet 0.5 s
    fired = rig.walk(0.3, person(distance=2.5))
    assert [f.why for f in fired] == ["walk_up"]
    await _settle()
    assert rig.sent == [{"clip_id": "hello", "dance": "groove", "wave_seconds": 3.0}]
    status = rig.greeter.status()
    assert status.greetings_today == 1 and status.last_greeted_at == "2026-11-26T03:00:00+00:00"
    assert status.phase == "cooldown"


async def test_walking_past_quickly_is_not_a_greeting():
    rig = Rig()
    assert rig.walk(0.3, person(distance=2.5)) == []
    rig.clock.t += 1.0                                        # gone, then back: a new streak
    assert rig.walk(0.3, person(distance=2.5)) == []
    assert rig.sent == []


async def test_too_far_is_never_greeted():
    rig = Rig()
    assert rig.walk(5.0, person(distance=4.5, facing=True)) == []
    assert rig.greeter.status().phase == "watching"


async def test_stands_and_faces_it():
    rig = Rig()
    # 3.5 m: outside the trigger distance, inside the facing distance.
    assert rig.walk(1.8, person(distance=3.5, facing=True)) == []
    fired = rig.walk(0.4, person(distance=3.5, facing=True))
    assert [f.why for f in fired] == ["facing"]


async def test_standing_there_not_facing_is_not_a_greeting():
    rig = Rig()
    assert rig.walk(5.0, person(distance=3.5, facing=False)) == []


async def test_facing_but_moving_is_not_a_greeting():
    rig = Rig()
    fired = []
    for i in range(40):
        fired += rig.walk(0.1, person(distance=3.5, x=0.1 + 0.02 * i, facing=True))
    assert fired == []


async def test_too_close_to_dance_waves_and_speaks_only():
    rig = Rig()
    rig.walk(0.7, person(distance=1.2))
    await _settle()
    assert rig.sent == [{"clip_id": "hello", "dance": None, "wave_seconds": 3.0}]


async def test_anyone_near_stops_the_dance():
    rig = Rig()
    rig.walk(0.7, person("t1", distance=2.5), person("t2", distance=4.8, x=0.7))
    await _settle()
    assert rig.sent[0]["dance"] == "groove"
    rig2 = Rig()
    # Someone 1.4 m away, read as short (1.2 m) -- nearer, never farther.
    near = Person("t2", (0.7, 0.3, 0.1, 1.2 / (1.4 * 2 * CAMERA.half_tan) - 0.0), 0.9)
    rig2.walk(0.7, person("t1", distance=2.5), near)
    await _settle()
    assert rig2.sent[0]["dance"] is None


async def test_someone_without_a_distance_stops_the_dance():
    rig = Rig()
    rig.walk(0.7, person("t1", distance=2.5), Person("t2", (0.3, 0.0, 0.4, 1.0), 0.9))
    await _settle()
    assert rig.sent[0]["dance"] is None


async def test_no_dance_in_the_setting_is_no_dance():
    rig = Rig(setting=SetGreeterParams(enabled=True, dance=None))
    rig.walk(0.7, person(distance=2.5))
    await _settle()
    assert rig.sent == [{"clip_id": None, "dance": None, "wave_seconds": 3.0}]


async def test_the_same_track_is_not_greeted_again_inside_the_cooldown():
    rig = Rig(setting=SetGreeterParams(enabled=True, cooldown_s=60))
    rig.walk(0.7, person("t1"))
    await _settle()
    assert len(rig.sent) == 1
    assert rig.walk(50, person("t1")) == []
    assert rig.greeter.status().phase == "cooldown"


async def test_a_different_track_inside_the_cooldown_waits_too():
    """At most one greeting per cooldown overall."""
    rig = Rig(setting=SetGreeterParams(enabled=True, cooldown_s=60))
    rig.walk(0.7, person("t1"))
    await _settle()
    # Elsewhere in the picture: somebody else, not t1 picked up again.
    assert rig.walk(30, person("t2", x=0.75)) == []
    # Past the cooldown, the new person is greeted.
    fired = rig.walk(31, person("t2", x=0.75))
    assert [f.key[1] for f in fired] == ["t2"]


async def test_someone_who_stays_in_view_is_greeted_once():
    """rover-jetson, 2026-11-27 20:48-20:50: cooldown 30 s, one person
    standing near the robot, greeted five times in a row. A walk-up or facing
    greeting is once per visit, however long the cooldown."""
    rig = Rig(setting=SetGreeterParams(enabled=True, cooldown_s=30))
    rig.walk(0.7, person("t1"))
    await _settle()
    assert len(rig.sent) == 1
    assert rig.walk(120, person("t1")) == []
    # Facing the robot, still in view, does not count as a new visit either.
    assert rig.walk(10, person("t1", facing=True)) == []


async def test_someone_who_leaves_and_comes_back_is_greeted_again():
    rig = Rig(setting=SetGreeterParams(enabled=True, cooldown_s=30))
    rig.walk(0.7, person("t1"))
    await _settle()
    # Out of view (frames with nobody) for longer than GREETED_GONE_S, and past the cooldown.
    rig.walk(GREETED_GONE_S + 31)
    fired = rig.walk(0.7, person("t1"))
    assert [f.key[1] for f in fired] == ["t1"]


async def test_a_short_gap_in_tracking_is_not_a_new_visit():
    """Perception drops a person for a few frames now and then; that is not
    leaving."""
    rig = Rig(setting=SetGreeterParams(enabled=True, cooldown_s=30))
    rig.walk(0.7, person("t1"))
    await _settle()
    rig.walk(31, person("t1"))
    rig.walk(GREETED_GONE_S - 2)               # gone, but not for long
    assert rig.walk(5, person("t1")) == []


async def test_a_perception_restart_does_not_reuse_a_greeted_id():
    rig = Rig(setting=SetGreeterParams(enabled=True, cooldown_s=30))
    rig.walk(0.7, person("t1"), source="perc-a")
    await _settle()
    rig.clock.t += 31
    # A restarted perception's t1 is someone else; past the overall cooldown it is greeted.
    fired = rig.walk(0.7, person("t1"), source="perc-b")
    assert [f.key for f in fired] == [("perc-b", "t1")]


@pytest.mark.parametrize("inputs,reason", [
    ({"mission_run": True}, "mission_running"),
    ({"control_owner": "operator-1"}, "operator_control"),
    ({"control_owner": "nav:goal-1"}, "nav_goal"),
    ({"control_owner": "mission:run-1"}, "mission_running"),
    ({"sdk_state": "ready"}, "lying_down"),
    ({"sdk_state": "stand_down"}, "lying_down"),
    ({"sdk_state": "walk_velocity_seq"}, "not_standing"),
    ({"sdk_state": None}, "robot_unreachable"),
    ({"link_up": False}, "robot_unreachable"),
    ({"estop": True}, "estop"),
    ({"fallen": True}, "fallen"),
    ({"battery_percent": 25.0}, "battery"),
    ({"battery_percent": None}, "battery"),
])
async def test_blocked_whenever_not_idle_and_standing(inputs, reason):
    rig = Rig(**inputs)
    assert rig.walk(3.0, person(distance=2.0, facing=True)) == []
    status = rig.greeter.status()
    assert (status.phase, status.blocked_reason) == ("blocked", reason)
    assert rig.sent == []


async def test_no_depth_and_no_usable_box_is_blocked():
    rig = Rig()
    assert rig.walk(3.0, Person("t1", (0.3, 0.0, 0.4, 1.0), 0.9)) == []
    assert rig.greeter.status().blocked_reason == "no_depth"


async def test_stale_detections_block_it():
    rig = Rig()
    rig.walk(0.3, person(distance=2.5))
    rig.clock.t += 2.0                                         # no frame for 2 s
    assert rig.greeter.tick() is None
    assert rig.greeter.status().blocked_reason == "no_detection"
    # And with no frame ever.
    fresh = Rig()
    assert fresh.greeter.status().blocked_reason == "no_detection"


async def test_a_greeting_that_did_not_complete_is_not_counted_but_waits_the_cooldown():
    rig = Rig()
    rig.result = "REJECTED_NOT_STANDING: the robot is not standing still"
    rig.walk(0.7, person())
    await _settle()
    status = rig.greeter.status()
    assert status.greetings_today == 0 and status.last_greeted_at is None
    assert rig.walk(10, person()) == []


async def test_greetings_today_starts_again_each_day():
    rig = Rig(setting=SetGreeterParams(enabled=True, cooldown_s=30))
    rig.walk(0.7, person("t1"))
    await _settle()
    assert rig.greeter.status().greetings_today == 1
    rig.wall.at += timedelta(days=1)
    assert rig.greeter.status().greetings_today == 0
    rig.clock.t += 31
    rig.walk(0.7, person("t2"))
    await _settle()
    assert rig.greeter.status().greetings_today == 1


async def test_status_transitions_and_each_change_is_reported():
    rig = Rig(setting=SetGreeterParams(enabled=False))
    rig.release.clear()
    assert rig.greeter.status().phase == "off"
    rig.greeter.apply(SetGreeterParams(enabled=True, cooldown_s=60))
    rig.walk(0.3, person())
    assert rig.greeter.status().phase == "watching"
    changes = rig.changes
    rig.walk(0.3, person())
    await _settle()
    assert rig.greeter.status().phase == "greeting"
    assert rig.changes > changes
    # While greeting, nothing else fires and no streak builds.
    assert rig.walk(1.0, person("t9")) == []
    rig.release.set()
    await _settle()
    assert rig.greeter.status().phase == "cooldown"
    rig.clock.t += 61
    rig.frame()
    rig.greeter.tick()
    assert rig.greeter.status().phase == "watching"
    rig.greeter.apply(SetGreeterParams(enabled=False))
    assert rig.greeter.status().phase == "off"


async def test_a_greet_press_shows_as_greeting():
    rig = Rig()
    rig.walk(0.2, person(distance=5.5))
    rig.greeting = True
    assert rig.greeter.status().phase == "greeting"
    assert rig.walk(2.0, person(distance=2.0)) == []


async def test_off_never_greets():
    rig = Rig(setting=SetGreeterParams(enabled=False))
    assert rig.walk(3.0, person(distance=2.0, facing=True)) == []
    assert rig.greeter.status().phase == "off" and rig.greeter.status().blocked_reason is None


def test_the_status_is_the_wire_model():
    status = Rig().greeter.status()
    assert isinstance(status, GreeterStatus)
    assert status.setting.clip_id == "hello"


# ---- SET_GREETER: persisted on the device ------------------------------------------


def _cmd(kind, params, by="operator-1"):
    return Command(command_id=f"c-{kind}-{id(params)}", robot_id="robot-dev-01", type=kind, label=kind,
                   params=params, initiated_by=by)


def _sender(make_config, fetcher=None, greeter=None):
    adapter = GreetAdapter()
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, lambda c: None, battery_percent_provider=lambda: 80.0,
                           clip_fetcher=fetcher or (lambda clip_id: b"\x00\x00" * 100), greeter=greeter)
    sender.greeting._sleep = Sleeps()
    return sender, safety, adapter


SETTING = {"enabled": True, "clip_id": "hello-ko", "dance": "bounce", "trigger_distance_m": 2.0,
           "facing_distance_m": 3.0, "dance_min_distance_m": 2.0, "cooldown_s": 120, "min_battery_pct": 40}


async def test_set_greeter_round_trips_and_survives_a_restart(make_config):
    rig = Rig(setting=SetGreeterParams(enabled=False))
    sender, _safety, adapter = _sender(make_config, greeter=rig.greeter)
    done = await sender.handle_command(_cmd("SET_GREETER", SETTING))
    assert done.current_stage == "execution_completed", done.failure_reason
    assert done.result["enabled"] is True and done.result["setting"]["dance"] == "bounce"
    assert rig.greeter.setting.trigger_distance_m == 2.0
    assert adapter.calls == []                                 # it moves nothing
    # On the device, whole, and the greeting with it.
    stored, problem = greeter_setting.load(SetGreeterParams)
    assert problem is None and stored == SetGreeterParams(**SETTING)
    assert greeter_setting.read_clip("hello-ko") == b"\x00\x00" * 100
    # A restart starts from it.
    restarted = Greeter(lambda p: None, idle_inputs, setting=stored)
    assert restarted.status().enabled is True


def test_a_restart_never_turns_it_on():
    # Nothing stored: off.
    assert greeter_setting.load(SetGreeterParams) == (None, None)
    assert Greeter(lambda p: None, idle_inputs, setting=None).status().phase == "off"
    # Stored off: off.
    greeter_setting.write(SetGreeterParams(enabled=False).model_dump(mode="json"))
    stored, _ = greeter_setting.load(SetGreeterParams)
    assert Greeter(lambda p: None, idle_inputs, setting=stored).status().phase == "off"


@pytest.mark.parametrize("content", ['{"enabled": "yes"}', "not json", '{"enabled": true, "cooldown_s": 1}'])
def test_an_unreadable_setting_is_off(content):
    where = Path(greeter_setting.setting_path())
    where.parent.mkdir(parents=True, exist_ok=True)
    where.write_text(content, encoding="utf-8")
    stored, problem = greeter_setting.load(SetGreeterParams)
    assert stored is None and problem is not None


async def test_turning_it_off_works_under_the_estop_latch_and_on_does_not(make_config):
    sender, safety, _adapter = _sender(make_config)
    safety.trigger_estop()
    off = await sender.handle_command(_cmd("SET_GREETER", {"enabled": False}))
    assert off.current_stage == "execution_completed", off.failure_reason
    on = await sender.handle_command(_cmd("SET_GREETER", {"enabled": True}))
    assert on.failure_reason == "REJECTED_ESTOP"


async def test_a_greeting_that_cannot_be_fetched_is_refused_and_nothing_written(make_config):
    def broken(_clip_id):
        raise OSError("backend unreachable")

    sender, _safety, _adapter = _sender(make_config, fetcher=broken)
    done = await sender.handle_command(_cmd("SET_GREETER", SETTING))
    assert done.failure_reason.startswith("REJECTED_CLIP_UNAVAILABLE")
    assert greeter_setting.load(SetGreeterParams) == (None, None)


@pytest.mark.parametrize("params", [{}, {"enabled": 1}, {"enabled": True, "trigger_distance_m": 9},
                                    {"enabled": True, "cooldown_s": True}, {"enabled": True, "dance": "jump"}])
async def test_set_greeter_refuses_bad_params(make_config, params):
    sender, _safety, _adapter = _sender(make_config)
    done = await sender.handle_command(_cmd("SET_GREETER", params))
    assert done.current_stage == "execution_failed"
    assert done.failure_reason.startswith("REJECTED_INVALID_PARAMS"), done.failure_reason


async def test_set_greeter_from_a_mission_is_refused(make_config):
    sender, _safety, _adapter = _sender(make_config)
    done = await sender.handle_command(_cmd("SET_GREETER", {"enabled": True}, by="mission:run-1"))
    assert done.failure_reason == "REJECTED_NOT_ALLOWED_IN_MISSION"


# ---- the watcher's greeting goes through the gate ----------------------------------


async def test_the_watcher_greets_through_the_same_gate(make_config):
    """main.build_greeter's send_greet: a GREET from `greeter`, no ack."""
    import main

    config = make_config()
    adapter = GreetAdapter()
    safety = SafetyManager(config)
    acks = []
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0,
                           clip_fetcher=lambda clip_id: b"\x00\x00" * 10)
    sender.greeting._sleep = Sleeps()
    greeter_setting.write(SetGreeterParams(enabled=True, dance=None).model_dump(mode="json"))
    watcher = main.build_greeter(config, sender, lambda: idle_inputs(), lambda: None)
    assert watcher is not None and watcher.setting.enabled
    clock = Clock()
    watcher._clock = clock
    for _ in range(8):
        clock.t += 0.1
        watcher.on_frame(PeopleFrame(clock.t, "s", "front", [person(distance=2.0)]))
        watcher.tick()
    for _ in range(50):
        await asyncio.sleep(0.01)
        if watcher._task is None and adapter.calls:
            break
    assert adapter.calls == ["wave", "wave", "balance_stand"]
    assert acks == []                                          # nothing on the ack topic
    assert watcher.status().greetings_today == 1
    # Someone takes control: the gate refuses the watcher, which is blocked anyway.
    safety.acquire_control("operator-1")
    blocked = await sender.handle_command(Command(
        command_id="g", robot_id="robot-dev-01", type="GREET", label="Greeter mode", params={},
        initiated_by="greeter"), on_ack=lambda c: None)
    assert blocked.failure_reason.startswith("REJECTED_NOT_CONTROL_OWNER")


def test_main_passes_the_status_as_a_keyword(make_config):
    import main

    latest = main._LatestState()
    latest.update("balance_stand", "STAND", "walk", "quad")
    status = Rig().greeter.status()
    update = main.build_state_update(make_config(), latest, "upright", None, None, "boot", "2026-11-26T00:00:00Z",
                                     greeter=status)
    assert update.greeter == status
    assert main.build_state_update(make_config(), latest, "upright", None, None, "boot",
                                   "2026-11-26T00:00:00Z").greeter is None


def test_idle_never_powers_down_mid_greeting():
    import main

    active = {"greeting": False}
    provider = main.make_idle_greeting_aware(lambda: False, lambda: active["greeting"])
    assert provider() is False
    active["greeting"] = True
    assert provider() is True


def test_nearest_is_for_measuring_the_camera():
    rig = Rig(setting=SetGreeterParams(enabled=False))
    assert rig.greeter.nearest() is None
    rig.frame(person("t1", distance=3.0), person("t2", distance=1.8, x=0.7))
    track_id, distance, source = rig.greeter.nearest()
    assert (track_id, source) == ("t2", "box_ground") and distance == pytest.approx(1.8, rel=1e-3)


# ---- a wave (0.0.38) ---------------------------------------------------------------


def arm_keypoints(bbox, offset=0.0, side="right", raised=True, conf=0.9):
    """No face; one arm's wrist `offset` to the side of its shoulder, above
    it (`raised`) or below it."""
    x, y, w, h = bbox
    points = list(FACE)
    shoulder, wrist = (6, 10) if side == "right" else (5, 9)
    sx, sy = x + w / 2, y + 0.3 * h
    points[shoulder] = (sx, sy, conf)
    points[wrist] = (sx + offset, sy - 0.1 if raised else sy + 0.2, conf)
    return points


def waver(track="t1", distance=3.5, offset=0.0, **kw):
    bbox = box_at(distance)
    return Person(track, bbox, 0.9, arm_keypoints(bbox, offset, **kw))


SWING = (0.0, 0.0, 0.04, 0.04)     # 2.5 Hz at 10 frames/s: right, right, left, left ...


def wave_for(rig, seconds, track="t1", distance=3.5, amplitude=1.0, others=(), **kw):
    fired = []
    end = rig.clock.t + seconds
    i = 0
    while rig.clock.t < end - 1e-9:
        rig.clock.t += 0.1
        rig.frame(waver(track, distance, SWING[i % 4] * amplitude, **kw), *others)
        i += 1
        what = rig.greeter.tick()
        if what is not None:
            fired.append(what)
    return fired


def test_direction_changes_count_only_real_swings():
    assert wave_direction_changes([0.0, 0.03, 0.0, 0.03]) == 2
    assert wave_direction_changes([0.0, 0.03, 0.0]) == 1
    assert wave_direction_changes([0.0, 0.01, 0.0, 0.01, 0.0, 0.01]) == 0      # jitter
    assert wave_direction_changes([0.0, 0.02, 0.04, 0.06]) == 0                # one long swing
    assert wave_direction_changes([0.05, 0.0, 0.05, 0.0]) == 2                 # starting leftwards
    assert wave_direction_changes([]) == 0 and wave_direction_changes([0.1]) == 0


def test_is_waving_needs_two_changes_inside_the_window():
    quick = [(0.0, 0.0), (0.2, 0.03), (0.4, 0.0), (0.6, 0.03)]
    assert is_waving(quick, now=0.6)
    slow = [(0.0, 0.0), (1.0, 0.03), (2.0, 0.0), (3.0, 0.03)]
    assert not is_waving(slow, now=3.0)


def test_a_wrist_counts_only_raised_above_its_shoulder_and_found():
    bbox = box_at(3.0)
    assert set(raised_wrists(Person("t", bbox, 0.9, arm_keypoints(bbox, 0.02)))) == {"right"}
    assert set(raised_wrists(Person("t", bbox, 0.9, arm_keypoints(bbox, side="left")))) == {"left"}
    assert raised_wrists(Person("t", bbox, 0.9, arm_keypoints(bbox, raised=False))) == {}
    assert raised_wrists(Person("t", bbox, 0.9, arm_keypoints(bbox, conf=0.2))) == {}
    assert raised_wrists(Person("t", bbox, 0.9, None)) == {}


async def test_a_wave_is_greeted_and_logged_as_one(caplog):
    rig = Rig()
    # 3.5 m: outside the walk-up distance, inside the facing distance, not facing.
    with caplog.at_level("WARNING", logger="robot_bridge.greeter"):
        fired = wave_for(rig, 1.5)
    assert [f.why for f in fired] == ["wave"]
    assert "trigger wave" in caplog.text
    await _settle()
    assert len(rig.sent) == 1


async def test_an_arm_held_up_still_is_not_a_wave():
    rig = Rig()
    assert wave_for(rig, 3.0, amplitude=0.0) == []
    assert wave_for(rig, 3.0, amplitude=0.25) == []           # 0.01 swings: jitter
    assert wave_for(rig, 3.0, amplitude=1.0, raised=False) == []
    assert rig.sent == []


async def test_a_wave_too_far_away_is_not_greeted():
    rig = Rig()
    assert wave_for(rig, 3.0, distance=4.5) == []


async def test_greet_on_wave_off_ignores_waves():
    rig = Rig(setting=SetGreeterParams(enabled=True, greet_on_wave=False))
    assert wave_for(rig, 3.0) == []


async def test_a_wave_never_bypasses_the_blocks():
    rig = Rig(estop=True)
    assert wave_for(rig, 3.0) == []
    assert rig.greeter.status().blocked_reason == "estop"
    rig = Rig(battery_percent=20.0)
    assert wave_for(rig, 3.0) == []


async def test_a_wave_is_answered_inside_the_overall_cooldown():
    rig = Rig()                                               # cooldown 300 s
    rig.walk(0.7, person("t1", distance=2.5))
    await _settle()
    assert len(rig.sent) == 1
    rig.clock.t += 10
    fired = wave_for(rig, 1.5, track="t2")
    assert [(f.key[1], f.why) for f in fired] == [("t2", "wave")]
    await _settle()
    # The same waver again inside WAVE_REPEAT_S: no.
    assert wave_for(rig, 20, track="t2") == []
    # After it: yes, though the overall cooldown still runs.
    rig.clock.t += WAVE_REPEAT_S
    fired = wave_for(rig, 1.5, track="t2")
    assert [f.why for f in fired] == ["wave"]


async def test_a_greeted_walker_who_waves_is_answered_after_a_short_gap():
    """rover-jetson, 2026-11-30 15:34: greeted by walk-up at :04, waved at
    :18, ignored for the old 30 s wave repeat. People wave as they come up,
    so that rule swallowed nearly every wave."""
    rig = Rig()
    rig.walk(0.7, person("t1", distance=2.5))
    await _settle()
    # Straight after the walk-up greeting: not twice at once.
    assert wave_for(rig, 1.5, track="t1") == []
    rig.clock.t += WAVE_AFTER_GREET_S
    assert [f.why for f in wave_for(rig, 1.5, track="t1")] == ["wave"]
    await _settle()
    # A second wave from them waits the wave repeat.
    rig.clock.t += WAVE_AFTER_GREET_S
    assert wave_for(rig, 10, track="t1") == []
    rig.clock.t += WAVE_REPEAT_S
    assert [f.why for f in wave_for(rig, 1.5, track="t1")] == ["wave"]


async def test_a_wave_greeting_starts_the_overall_cooldown():
    rig = Rig()
    fired = wave_for(rig, 1.5)
    assert [f.why for f in fired] == ["wave"]
    await _settle()
    rig.clock.t += 5
    assert rig.walk(3.0, person("t7", distance=2.0)) == []
    assert rig.greeter.status().phase == "cooldown"


async def test_set_greeter_keeps_greet_on_wave_and_an_older_file_reads_true(make_config):
    rig = Rig(setting=SetGreeterParams(enabled=False))
    sender, _safety, _adapter = _sender(make_config, greeter=rig.greeter)
    done = await sender.handle_command(_cmd("SET_GREETER", {**SETTING, "greet_on_wave": False}))
    assert done.current_stage == "execution_completed", done.failure_reason
    assert done.result["setting"]["greet_on_wave"] is False
    assert rig.greeter.setting.greet_on_wave is False
    stored, problem = greeter_setting.load(SetGreeterParams)
    assert problem is None and stored.greet_on_wave is False
    # A setting stored by a 0.0.36 bridge has no greet_on_wave: on.
    older = dict(SETTING)
    Path(greeter_setting.setting_path()).write_text(json.dumps(older), encoding="utf-8")
    stored, problem = greeter_setting.load(SetGreeterParams)
    assert problem is None and stored.greet_on_wave is True


# ---- an operator using the robot pauses Greeter mode (2026-11-27) -------------------


async def test_an_operator_command_pauses_the_greeter():
    """rover-jetson, 2026-11-27 21:06:49: a pose from the console (nobody
    holding control), and a greeting 7 s later took the robot out of it."""
    rig = Rig(setting=SetGreeterParams(enabled=True, cooldown_s=30))
    rig.greeter.operator_activity()
    assert rig.walk(OPERATOR_QUIET_S - 1, person("t1")) == []
    status = rig.greeter.status()
    assert (status.phase, status.blocked_reason) == ("blocked", "operator_control")
    fired = rig.walk(2, person("t1"))
    assert [f.key[1] for f in fired] == ["t1"]


async def test_releasing_control_ends_the_pause_at_once(make_config):
    """Operator, 2026-11-30: once control is released, greet again."""
    rig = Rig(setting=SetGreeterParams(enabled=True, cooldown_s=30))
    sender, _safety, _adapter = _sender(make_config, greeter=rig.greeter)
    await sender.handle_command(_cmd("SET_STATE", {"state": "balance_stand"}))
    assert rig.walk(0.7, person("t1")) == []
    assert rig.greeter.status().blocked_reason == "operator_control"
    await sender.handle_command(_cmd("RELEASE_CONTROL", {}))
    # Greeted straight away, not 2 min later.
    fired = rig.walk(0.7, person("t1"))
    assert [(f.key[1], f.why) for f in fired] == [("t1", "walk_up")]


async def test_each_operator_command_starts_the_pause_again():
    rig = Rig(setting=SetGreeterParams(enabled=True, cooldown_s=30))
    rig.greeter.operator_activity()
    rig.walk(OPERATOR_QUIET_S - 10, person("t1"))
    rig.greeter.operator_activity()
    assert rig.walk(OPERATOR_QUIET_S - 1, person("t1")) == []


async def test_a_pose_through_the_command_route_pauses_the_greeter(make_config):
    rig = Rig(setting=SetGreeterParams(enabled=True, cooldown_s=30))
    sender, _safety, _adapter = _sender(make_config, greeter=rig.greeter)
    await sender.handle_command(_cmd("SET_STATE", {"state": "balance_stand"}))
    assert rig.walk(0.7, person("t1")) == []
    assert rig.greeter.status().blocked_reason == "operator_control"


@pytest.mark.parametrize("kind, params, by", [
    ("SET_GREETER", {"enabled": True}, "operator-1"),    # switching it on is not using the robot
    # Switching AI detection on, which greeting needs (2026-11-30: it held
    # Greeter mode off for 2 min), and other settings that move nothing.
    ("SET_DETECTION", {"enabled": True}, "operator-1"),
    ("SNAPSHOT", {}, "operator-1"),
    ("SET_SPEAK_VOLUME", {"volume": 50}, "operator-1"),
    ("GREET", {}, "greeter"),                             # its own greetings
])
async def test_what_does_not_pause_the_greeter(make_config, kind, params, by):
    rig = Rig(setting=SetGreeterParams(enabled=True, cooldown_s=30))
    sender, _safety, _adapter = _sender(make_config, greeter=rig.greeter)
    await sender.handle_command(_cmd(kind, params, by=by), on_ack=lambda c: None)
    await _settle()
    rig.frame(person("t1"))
    assert rig.greeter.status().blocked_reason is None


# ---- the same person under a new track id (2026-11-30) ---------------------------


async def test_the_same_person_under_a_new_track_id_is_not_greeted_again():
    """rover-jetson 2026-11-30 15:32-15:34: one person at the robot, a new
    track id each time perception lost them, a greeting every 30 s."""
    rig = Rig(setting=SetGreeterParams(enabled=True, clip_id="hello", cooldown_s=30))
    assert [f.key[1] for f in rig.walk(1.0, person("t1", distance=1.0))] == ["t1"]
    await _settle()
    rig.walk(2.0)                                         # lost for 2 s
    # Back where they were, as t2, past the cooldown: the same person.
    assert rig.walk(40, person("t2", distance=1.0, x=0.42)) == []


async def test_a_newcomer_beside_a_greeted_person_is_greeted():
    rig = Rig(setting=SetGreeterParams(enabled=True, clip_id="hello", cooldown_s=30))
    rig.walk(1.0, person("t1", distance=1.0))
    await _settle()
    # t1 stays in view; t2 arrives next to them: two people, never merged.
    fired = rig.walk(40, person("t1", distance=1.0), person("t2", distance=1.0, x=0.45))
    assert [f.key[1] for f in fired] == ["t2"]


async def test_a_newcomer_elsewhere_after_the_greeted_one_left_is_greeted():
    rig = Rig(setting=SetGreeterParams(enabled=True, clip_id="hello", cooldown_s=30))
    rig.walk(1.0, person("t1", distance=1.0, x=0.1))
    await _settle()
    rig.walk(2.0)
    fired = rig.walk(40, person("t2", distance=1.0, x=0.7))
    assert [f.key[1] for f in fired] == ["t2"]


async def test_someone_gone_longer_than_the_pick_up_gap_is_a_new_visit():
    rig = Rig(setting=SetGreeterParams(enabled=True, clip_id="hello", cooldown_s=30))
    rig.walk(1.0, person("t1", distance=1.0))
    await _settle()
    rig.walk(GREETED_GONE_S + 31)
    fired = rig.walk(2.0, person("t2", distance=1.0))
    assert [f.key[1] for f in fired] == ["t2"]


# ---- the "hand" trigger (0.0.39) --------------------------------------------------

HAND = SetGreeterParams(enabled=True, clip_id="hello", cooldown_s=30, trigger="hand")


def hand_for(rig, seconds, track="t1", distance=2.0, every=1, raised=True):
    """A hand held up (no swing) for `seconds`, seen in every `every`-th frame
    (a blurred wrist drops out of the others); the person is in every frame."""
    fired = []
    end = rig.clock.t + seconds
    i = 0
    while rig.clock.t < end - 1e-9:
        rig.clock.t += 0.1
        bbox = box_at(distance)
        up = raised and i % every == 0
        rig.frame(Person(track, bbox, 0.9, arm_keypoints(bbox, raised=up)))
        i += 1
        what = rig.greeter.tick()
        if what is not None:
            fired.append(what)
    return fired


async def test_a_hand_held_up_a_second_is_greeted_and_reported(caplog):
    rig = Rig(setting=HAND)
    with caplog.at_level("WARNING", logger="robot_bridge.greeter"):
        fired = hand_for(rig, 1.5)
    assert [f.why for f in fired] == ["hand"]
    assert "trigger hand" in caplog.text
    await _settle()
    status = rig.greeter.status()
    assert (status.last_reason, status.last_distance_m) == ("hand", 2.0)


async def test_a_hand_up_too_briefly_is_not_greeted():
    rig = Rig(setting=HAND)
    assert hand_for(rig, 0.7) == []


async def test_hand_mode_does_not_greet_someone_just_walking_up():
    rig = Rig(setting=HAND)
    assert rig.walk(10, person("t1", distance=1.0)) == []
    assert hand_for(rig, 5, raised=False) == []
    assert rig.sent == []


async def test_a_hand_seen_in_only_some_frames_still_counts():
    """2026-11-30: a raised hand showed in <= 5 of 15 frames most of the time."""
    rig = Rig(setting=HAND)
    assert [f.why for f in hand_for(rig, 2.0, every=3)] == ["hand"]


async def test_a_hand_kept_up_is_greeted_once():
    rig = Rig(setting=HAND)
    hand_for(rig, 1.5)
    await _settle()
    assert hand_for(rig, 60) == []
    assert len(rig.sent) == 1


async def test_lowered_and_raised_again_after_the_repeat_is_greeted_again():
    rig = Rig(setting=HAND)
    hand_for(rig, 1.5)
    await _settle()
    hand_for(rig, 2.0, raised=False)                       # down
    assert hand_for(rig, 5) == []                          # up again, inside 30 s
    hand_for(rig, WAVE_REPEAT_S, raised=False)
    assert [f.why for f in hand_for(rig, 1.5)] == ["hand"]


async def test_a_hand_beyond_the_facing_distance_is_not_greeted():
    rig = Rig(setting=HAND)                                # facing_distance_m 4.0
    assert hand_for(rig, 3, distance=5.0) == []


async def test_a_wave_also_counts_in_hand_mode():
    rig = Rig(setting=HAND)
    assert [f.why for f in wave_for(rig, 1.5, distance=2.0)] in (["wave"], ["hand"])


async def test_approach_mode_ignores_a_still_hand():
    """The default trigger: a held hand with no swing is not a wave."""
    rig = Rig()
    assert hand_for(rig, 5, distance=3.5) == []            # outside the walk-up distance, not facing


def test_people_distances_for_the_walk_slowdown():
    r = Rig()
    assert r.greeter.people_distances() is None              # no frame yet
    r.frame(person(distance=2.0), person("t2", distance=4.0))
    found = r.greeter.people_distances()
    assert len(found) == 2 and found[0] == pytest.approx(2.0, abs=0.3) and found[1] > found[0]
    r.clock.t += 5.0                                         # old frame: no frame
    assert r.greeter.people_distances() is None
