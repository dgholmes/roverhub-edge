"""The 3-D finder's decisions (cloud_finder_node.decide and friends), with no
ROS: the synthetic room of test_cloud_localiser.py, found from anywhere,
near a hint, and refused when the scan is of somewhere else or the whole map
disagrees."""
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from nav_stack import cloud_finder_node as cf  # noqa: E402
from nav_stack import cloud_localiser as cl  # noqa: E402
from nav_stack import cloud_localiser_node as cn  # noqa: E402
import test_cloud_localiser as tcl  # noqa: E402

MOUNT = (0.234, 0.015, 0.0, 0.0)     # base_link -> livox_level (z 0: the synthetic lidar is at LIDAR_Z)


@pytest.fixture(scope="module")
def room():
    rng = np.random.default_rng(0)
    surfaces = tcl._room(rng)
    return surfaces, cl.build_map(surfaces)


def _scan_of(rng, surfaces, base):
    lidar = cn.base_to_lidar(base, MOUNT, tcl.LIDAR_Z)
    return cl.prepare_scan(tcl._scan_at(rng, surfaces, (lidar[0], lidar[1], lidar[3])))


def _err(pose, truth):
    return math.hypot(pose[0] - truth[0], pose[1] - truth[1]), abs(math.degrees(cl._wrap(pose[2] - truth[2])))


def _elsewhere(rng):
    other = [tcl._plane(rng, (-6, -6, -tcl.LIDAR_Z), (12, 0, 0), (0, 12, 0), 60)]
    for cx, cy in rng.uniform(-6, 6, (25, 2)):
        other.append(tcl._box(rng, (cx, cy, -tcl.LIDAR_Z), (cx + 0.2, cy + 0.2, rng.uniform(0.3, 2.0) - tcl.LIDAR_Z)))
    return cl.prepare_scan(np.concatenate(other))


# --- the search -----------------------------------------------------------------------------


def test_the_whole_map_finds_a_robot_with_no_hint_as_base_links_pose(room):
    surfaces, cmap = room
    truth = (7.0, 2.0, math.radians(150.0))
    ans = cf.decide(cmap, _scan_of(np.random.default_rng(1), surfaces, truth), MOUNT, None)
    assert ans.accepted and ans.reason is None and ans.searched == "whole_map"
    d, a = _err(ans.pose, truth)
    assert d < 0.05 and a < 1.0
    assert ans.fit >= cl.MIN_FIT


def test_a_set_position_hint_searches_near_it_only(room):
    surfaces, cmap = room
    truth = (2.5, 2.0, math.radians(10.0))
    calls = []

    def locate(*args, **kw):
        calls.append(kw.get("hint_xy"))
        return cl.locate(*args, **kw)
    hint = (truth[0] + 0.6, truth[1] - 0.4, truth[2] + 0.5)
    ans = cf.decide(cmap, _scan_of(np.random.default_rng(2), surfaces, truth), MOUNT, hint, 3.0, False,
                    locate=locate)
    assert ans.accepted and ans.searched == "near" and ans.whole_map is None
    assert len(calls) == 1 and calls[0] is not None          # never the whole map
    assert _err(ans.pose, truth)[0] < 0.05


def test_near_then_whole_map_keeps_the_local_answer_when_the_whole_map_agrees(room):
    surfaces, cmap = room
    truth = (5.0, 4.5, math.radians(80.0))
    ans = cf.decide(cmap, _scan_of(np.random.default_rng(3), surfaces, truth), MOUNT,
                    (5.3, 4.2, math.radians(60.0)), 3.0, True)
    assert ans.accepted and ans.searched == "near+whole_map" and ans.whole_map == "agrees"
    assert _err(ans.pose, truth)[0] < 0.05


def test_a_carried_robot_far_from_its_last_pose_is_found_by_the_whole_map(room):
    """The saved pose is 5 m from where the robot now stands: the local
    search may refuse or pick a wrong place, and the whole map decides."""
    surfaces, cmap = room
    truth = (7.5, 1.6, math.radians(170.0))
    ans = cf.decide(cmap, _scan_of(np.random.default_rng(4), surfaces, truth), MOUNT,
                    (2.5, 2.0, math.radians(10.0)), 1.0, True)
    if ans.accepted:
        assert _err(ans.pose, truth)[0] < 0.05
    else:  # never a confident wrong pose
        assert ans.reason in ("ambiguous", "poor_fit")


def _fake(accepted, pose, reason=None, score=1.0, fit=0.9):
    return cl.LocateResult(accepted, None if accepted else reason, pose, fit, score, 0.0, [], 0.1)


def test_a_local_answer_the_whole_map_places_elsewhere_is_refused_as_ambiguous():
    near = _fake(True, (1.0, 1.0, 0.5, 0.0))
    whole = _fake(True, (6.0, 3.0, 0.5, 1.0))
    answers = iter([near, whole])
    ans = cf.decide(None, None, MOUNT, (0.8, 1.0, 0.0), 3.0, True, locate=lambda *a, **k: next(answers))
    assert (ans.accepted, ans.reason, ans.whole_map) == (False, "ambiguous", "disagrees")


def test_a_local_refusal_leaves_the_whole_maps_answer():
    near = _fake(False, (1.0, 1.0, 0.5, 0.0), "poor_fit")
    whole = _fake(True, (6.0, 3.0, 0.5, 1.0))
    answers = iter([near, whole])
    ans = cf.decide(None, None, MOUNT, (0.8, 1.0, 0.0), 3.0, True, locate=lambda *a, **k: next(answers))
    assert ans.accepted and ans.whole_map is None and ans.searched == "near+whole_map"
    assert ans.pose == pytest.approx(cn.lidar_to_base(whole.pose, MOUNT))
    assert ans.seconds == pytest.approx(0.2)


@pytest.mark.parametrize("reason", ["ambiguous", "poor_fit", "crowded", "no_scan"])
def test_every_locate_refusal_is_passed_on_never_applied(reason):
    ans = cf.decide(None, None, MOUNT, None, locate=lambda *a, **k: _fake(False, (1.0, 1.0, 0.5, 0.0), reason))
    assert (ans.accepted, ans.reason) == (False, reason)
    assert reason in cf.FIND_REASONS


def test_a_scan_of_somewhere_else_is_refused(room):
    _, cmap = room
    ans = cf.decide(cmap, _elsewhere(np.random.default_rng(9)), MOUNT, None)
    assert not ans.accepted and ans.reason in ("poor_fit", "ambiguous", "crowded")


# --- the contract ---------------------------------------------------------------------------


def test_parse_request_takes_the_contract_and_defaults_the_radius():
    req = cf.parse_request(json.dumps({"token": "a1", "hint": {"x": 1, "y": 2.5, "yaw": 0.1},
                                       "whole_map": True}))
    assert req == {"token": "a1", "hint": (1.0, 2.5, 0.1), "radius_m": cf.LOCATE_HINT_RADIUS_M,
                   "whole_map": True}
    assert cf.parse_request(json.dumps({"token": "b", "hint": None}))["whole_map"] is False


@pytest.mark.parametrize("bad", [
    "nope", "[]", json.dumps({"hint": None}), json.dumps({"token": "", "hint": None}),
    json.dumps({"token": "t", "hint": {"x": 1, "y": "2", "yaw": 0}}),
    json.dumps({"token": "t", "hint": {"x": 1, "y": float("nan"), "yaw": 0}}),
    json.dumps({"token": "t", "hint": None, "radius_m": 0}),
    json.dumps({"token": "t", "hint": None, "whole_map": 1}),
])
def test_parse_request_refuses_what_it_cannot_use(bad):
    assert isinstance(cf.parse_request(bad), str)


def test_the_result_message_names_every_field_the_relay_reads():
    ans = cf.FindAnswer(True, None, (1.0, 2.0, 0.5), 0.91, 2.4, 3.2, "near+whole_map", "agrees", 7)
    msg = cf.result_message("tok", ans)
    assert msg == {"token": "tok", "accepted": True, "reason": None, "pose": {"x": 1.0, "y": 2.0, "yaw": 0.5},
                   "fit": 0.91, "rival_ratio": 2.4, "seconds": 3.2, "searched": "near+whole_map",
                   "whole_map": "agrees", "frames": 7}
    off = cf.result_message("t2", cf.refusal("no_scan", "whole_map"))
    assert (off["accepted"], off["reason"], off["pose"], off["searched"]) == (False, "no_scan", None, "whole_map")


def test_searched_for_says_what_a_request_will_search():
    assert cf.searched_for(None, True) == "whole_map"
    assert cf.searched_for((0, 0, 0), False) == "near"
    assert cf.searched_for((0, 0, 0), True) == "near+whole_map"


# --- frames and the map's lifetime -----------------------------------------------------------


def test_frames_are_merged_only_where_the_newest_was_taken():
    still = (1.0, 1.0, 0.0)
    assert cf.frames_to_merge([still, still, (1.01, 1.0, 0.01), still]) == [0, 1, 2, 3]
    # walked away mid-collection: only the frames at the newest's pose
    assert cf.frames_to_merge([(0.0, 0.0, 0.0), (0.5, 0.0, 0.0), still, still]) == [2, 3]
    # turned on the spot
    assert cf.frames_to_merge([(1.0, 1.0, 0.2), still]) == [1]
    assert cf.frames_to_merge([None, still]) == [1]
    assert cf.frames_to_merge([still, None]) == [1]
    assert cf.frames_to_merge([]) == []


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def test_the_map_is_loaded_on_first_use_kept_and_dropped_when_idle():
    clock, loads = Clock(), []
    holder = cf.MapHolder(lambda: loads.append(1) or object(), keep_s=120.0, clock=clock)
    assert not holder.held and not holder.release_if_idle()
    first = holder.get()
    assert holder.get() is first and len(loads) == 1
    clock.t += 119.0
    assert not holder.release_if_idle()
    holder.get()                          # used again: the clock restarts
    clock.t += 119.0
    assert not holder.release_if_idle() and holder.held
    clock.t += 2.0
    assert holder.release_if_idle() and not holder.held
    holder.get()
    assert len(loads) == 2


def test_the_start_up_prepare_holds_nothing_afterwards():
    loads = []
    holder = cf.MapHolder(lambda: loads.append(1) or object())
    holder.prepare()
    assert loads == [1] and not holder.held
