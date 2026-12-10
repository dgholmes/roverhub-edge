"""The relay child's side of the 3-D finder (nav_relay_process THE 3-D
FINDER): the find line, the finder's result contract, and CloudFind's accept
/ refuse / drop mapping, without ROS."""
import json
import threading

import pytest

from nav_relay_process import (
    MATCHED_COV,
    CloudFind,
    FinderWatch,
    find_result_line,
    parse_command_line,
    parse_finder_result,
)


def _line(**find):
    body = {"id": 3, "hint": {"x": 1.0, "y": 2.0, "yaw": 0.5}, "whole_map": True}
    body.update(find)
    return parse_command_line(json.dumps({"find": body}))


def test_a_find_line_parses_with_defaults():
    got = _line()
    assert got == {"find": {"id": 3, "hint": {"x": 1.0, "y": 2.0, "yaw": 0.5}, "radius_m": None,
                            "whole_map": True, "wait_s": 40.0}}
    assert _line(hint=None, whole_map=False)["find"]["hint"] is None


@pytest.mark.parametrize("change, words", [
    ({"id": None}, "needs an id"),
    ({"hint": {"x": 1.0, "y": 2.0}}, "yaw"),
    ({"radius_m": -1}, "radius_m"),
    ({"whole_map": "yes"}, "whole_map"),
    ({"wait_s": 0}, "wait_s"),
    ({"wait_s": 500}, "wait_s"),
])
def test_a_bad_find_line_is_refused(change, words):
    body = {"id": 3, "hint": None, "whole_map": False}
    body.update(change)
    if body["id"] is None:
        del body["id"]
    got = parse_command_line(json.dumps({"find": body}))
    assert isinstance(got, str) and words in got


def _answer(token="t1", accepted=True, reason=None, pose=(4.0, 5.0, 1.0), **extra):
    obj = {"token": token, "accepted": accepted, "reason": reason,
           "pose": None if pose is None else {"x": pose[0], "y": pose[1], "yaw": pose[2]},
           "fit": 0.71, "rival_ratio": 0.4, "seconds": 2.5, "searched": "near+whole_map",
           "whole_map": "agrees", "frames": 10}
    obj.update(extra)
    return json.dumps(obj)


def test_the_finders_result_contract():
    ok = parse_finder_result(_answer())
    assert ok["accepted"] and ok["pose"] == {"x": 4.0, "y": 5.0, "yaw": 1.0}
    assert parse_finder_result(_answer(accepted=False, reason="ambiguous"))["reason"] == "ambiguous"
    assert isinstance(parse_finder_result(_answer(pose=None)), str)          # accepted needs a pose
    assert isinstance(parse_finder_result(_answer(reason="poor_fit")), str)  # accepted has no reason
    assert isinstance(parse_finder_result(_answer(accepted=False, reason="nope")), str)
    assert isinstance(parse_finder_result(_answer(searched="everywhere")), str)
    assert isinstance(parse_finder_result("{bad"), str)


class Rig:
    """CloudFind round fakes; the finder answers from `reply(body)`."""

    def __init__(self, reply=None, cloud=False, available=True, goal=False):
        self.cloud, self.up, self.goal = cloud, available, goal
        self.sent, self.published, self.lines = [], [], []
        self.pose_at = 1.0
        self.reply = reply
        self.now = 0.0
        self.find = CloudFind(
            lambda: self.cloud, lambda: self.up, self._send, self._publish, lambda: self.goal,
            lambda pose: True, lambda: self.pose_at, threading.RLock(), self.lines.append,
            clock=lambda: self.now, token=lambda: "t1")

    def _send(self, body):
        self.sent.append(body)
        if self.reply is not None:
            data = self.reply(body)
            if data is not None:
                assert self.find.deliver(data) is None

    def _publish(self, pose, cov):
        self.published.append((pose, cov))

    def run(self, **request):
        body = {"id": 7, "hint": {"x": 1.0, "y": 2.0, "yaw": 0.0}, "radius_m": None,
                "whole_map": True, "wait_s": 5.0}
        body.update(request)
        self.find.run(body)
        assert len(self.lines) == 1
        return self.lines[-1]["find_result"]


def test_an_accepted_answer_seeds_amcl_with_the_matched_covariance():
    rig = Rig(reply=lambda body: _answer())
    out = rig.run()
    assert out["outcome"] == "placed" and out["reason"] is None and out["settled"] is True
    assert (out["x"], out["y"], out["yaw"]) == (4.0, 5.0, 1.0)
    assert rig.published == [((4.0, 5.0, 1.0), MATCHED_COV)]
    assert rig.sent == [{"token": "t1", "hint": {"x": 1.0, "y": 2.0, "yaw": 0.0}, "whole_map": True}]


def test_a_refusal_is_passed_on_and_nothing_is_published():
    rig = Rig(reply=lambda body: _answer(accepted=False, reason="ambiguous", pose=(9.0, 9.0, 0.0)))
    out = rig.run()
    assert out["outcome"] == "refused" and out["reason"] == "ambiguous"
    assert rig.published == []


@pytest.mark.parametrize("rig_kw, reason", [
    ({"cloud": True}, "cloud_localiser"),
    ({"available": False}, "no_finder"),
    ({"goal": True}, "goal_active"),
])
def test_nothing_is_searched_when_it_must_not_be(rig_kw, reason):
    rig = Rig(reply=lambda body: _answer(), **rig_kw)
    out = rig.run()
    assert out["outcome"] == "unavailable" and out["reason"] == reason
    assert rig.sent == [] and rig.published == []


def test_no_answer_is_a_timeout():
    rig = Rig(reply=None)
    rig.now = 0.0

    def later(body):
        rig.now = 100.0   # the wait has passed
        return None
    rig.reply = later
    out = rig.run()
    assert out["outcome"] == "unavailable" and out["reason"] == "timeout" and rig.published == []


@pytest.mark.parametrize("meanwhile, reason", [("goal", "goal_active"), ("placed", "superseded")])
def test_an_answer_overtaken_while_it_searched_is_dropped(meanwhile, reason):
    rig = Rig()

    def reply(body):
        if meanwhile == "goal":
            rig.goal = True
        else:
            rig.pose_at = 2.0   # Set position published meanwhile
        return _answer()
    rig.goal = False
    # goal_active is checked once before sending: flip it only in the reply
    rig.reply = reply
    out = rig.run()
    assert out["outcome"] == "dropped" and out["reason"] == reason
    assert rig.published == []
    assert out["x"] == 4.0   # what was not applied is still told


def test_an_answer_for_another_token_is_not_taken():
    rig = Rig()
    assert rig.find.deliver(_answer(token="other")) == "nothing is waiting for it"


def test_a_second_find_while_one_runs_is_busy():
    gate = threading.Event()
    rig = Rig()

    def reply(body):
        gate.wait(2)
        return _answer()
    rig.reply = reply
    first = threading.Thread(target=rig.find.run, args=({"id": 1, "hint": None, "radius_m": None,
                                                          "whole_map": False, "wait_s": 5.0},))
    first.start()
    while not rig.sent:
        pass
    rig.find.run({"id": 2, "hint": None, "radius_m": None, "whole_map": False, "wait_s": 5.0})
    gate.set()
    first.join(3)
    by_id = {line["find_result"]["id"]: line["find_result"] for line in rig.lines}
    assert by_id[2]["outcome"] == "unavailable" and by_id[2]["reason"] == "busy"
    assert by_id[1]["outcome"] == "placed"


def test_the_finder_watch_says_each_change_once():
    watch = FinderWatch()
    assert watch.count(0) == [{"finder": {"available": False}}]
    assert watch.count(0) == []
    assert watch.count(1) == [{"finder": {"available": True}}] and watch.available()


def test_a_result_line_without_an_answer_has_null_numbers():
    out = find_result_line(1, "unavailable", "no_finder", "whole_map")["find_result"]
    assert out["x"] is None and out["fit"] is None and out["whole_map"] is None and out["settled"] is False


# ---- floors (0.0.45, nav_relay_process FLOORS) --------------------------------------------


def test_a_find_for_a_floor_asks_the_finder_for_it():
    assert _line(floor=1)["find"]["floor"] == 1
    assert "floor" not in _line()["find"]                       # single-floor: as before
    assert isinstance(_line(floor=-1), str) and isinstance(_line(floor="1"), str)
    rig = Rig(reply=lambda body: _answer(floor=body.get("floor")))
    out = rig.run(floor=1)
    assert rig.sent[0]["floor"] == 1 and out["outcome"] == "placed"


def test_an_answer_that_does_not_echo_the_floor_is_never_applied():
    """A finder older than floors searched whatever it was started on."""
    rig = Rig(reply=lambda body: _answer())
    out = rig.run(floor=2)
    assert out["outcome"] == "refused" and out["reason"] == "no_map"
    assert rig.published == []
    rig = Rig(reply=lambda body: _answer(floor=0))
    assert rig.run(floor=2)["outcome"] == "refused" and rig.published == []


def test_a_result_without_a_floor_parses_as_before():
    assert "floor" not in parse_finder_result(_answer())
    assert parse_finder_result(_answer(floor=3))["floor"] == 3
