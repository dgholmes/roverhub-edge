"""cloud_find.py: when the bridge asks the 3-D finder to find the robot, and
when it must not (module doc WHEN / NEVER), with a fake NavLink."""
import logging

import pytest

from cloud_find import (
    FIND_MAX_INTERVAL_S,
    FIND_MIN_INTERVAL_S,
    NO_FINDER_GRACE_S,
    PENDING_MAX_AGE_S,
    CloudFinder,
    FindPolicy,
    build_cloud_finder,
)
from nav_link import FindResult, LocalisationVerdict, NavLinkError, PoseSample


def _result(outcome="placed", reason=None, pose=(4.0, 5.0, 1.0)):
    return FindResult(outcome, reason, "near+whole_map", pose, 0.7, 0.4, 2.0, "agrees", True)


class FakeLink:
    def __init__(self, answers=None):
        self.available = True
        self.localiser_mode = "amcl"
        self.finder_available = True
        self.last_localisation = None
        self.last_pose = None
        self.placements = 0
        self.asked = []
        self.answers = list(answers or [])

    async def find(self, hint, *, radius_m=None, whole_map=False, wait_s=40.0):
        self.asked.append({"hint": hint, "radius_m": radius_m, "whole_map": whole_map, "wait_s": wait_s})
        answer = self.answers.pop(0) if self.answers else _result()
        if isinstance(answer, Exception):
            raise answer
        return answer


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def _finder(link=None, **kw):
    clock = Clock()
    link = link or FakeLink()
    state = {"goal": False, "survey": False, "found": []}
    finder = CloudFinder(link, goal_active=lambda: state["goal"], survey_busy=lambda: state["survey"],
                         on_found=lambda r, src: state["found"].append(src), clock=clock, **kw)
    return finder, link, clock, state


# --- WHEN 1: after start --------------------------------------------------------


async def test_an_unconfirmed_restore_finds_near_then_the_whole_map(caplog):
    finder, link, clock, state = _finder()
    finder.want("restore", (1.0, 2.0, 0.3), "the restored position was not confirmed")
    with caplog.at_level(logging.INFO, logger="robot_bridge.cloud_find"):
        got = await finder.tick()
    assert got.placed and state["found"] == ["restore"]
    assert link.asked == [{"hint": (1.0, 2.0, 0.3), "radius_m": None, "whole_map": True, "wait_s": 40.0}]
    assert "found the robot with the 3-D map at (4.00, 5.00) facing 57.3 deg (fit 0.70" in caplog.text


async def test_no_saved_pose_searches_the_whole_map():
    finder, link, clock, state = _finder()
    finder.want("no_saved_pose", None, "no saved position")
    await finder.tick()
    assert link.asked[0]["hint"] is None and link.asked[0]["whole_map"] is False


async def test_a_refusal_is_logged_in_words_and_places_nothing(caplog):
    finder, link, clock, state = _finder(FakeLink([_result("refused", "ambiguous")]))
    finder.want("restore", (1.0, 2.0, 0.3), "x")
    with caplog.at_level(logging.WARNING, logger="robot_bridge.cloud_find"):
        got = await finder.tick()
    assert got.outcome == "refused" and state["found"] == []
    assert "more than one place on the map fits the scan about as well" in caplog.text
    assert "it stays at the restored position" in caplog.text


# --- NEVER --------------------------------------------------------------------------


async def test_nothing_runs_while_a_goal_walks_or_a_survey_records():
    finder, link, clock, state = _finder()
    finder.want("no_saved_pose", None, "x")
    state["goal"] = True
    assert await finder.tick() is None
    state["goal"], state["survey"] = False, True
    assert await finder.tick() is None
    assert link.asked == [] and finder.pending is not None   # it waits
    state["survey"] = False
    assert (await finder.tick()).placed


async def test_an_operator_placement_cancels_a_wish():
    finder, link, clock, state = _finder()
    finder.want("no_saved_pose", None, "x")
    link.placements += 1
    assert await finder.tick() is None and link.asked == [] and finder.pending is None


async def test_the_lidar_vouching_again_cancels_a_wish():
    finder, link, clock, state = _finder()
    finder.want("lost", (1.0, 1.0, 0.0), "x")
    link.last_localisation = LocalisationVerdict(True, "the pre-walk check passed", clock.t, "check")
    assert await finder.tick() is None and link.asked == []


async def test_a_map_without_a_finder_is_exactly_as_before(caplog):
    finder, link, clock, state = _finder()
    link.finder_available = False
    finder.want("no_saved_pose", None, "x")
    with caplog.at_level(logging.INFO, logger="robot_bridge.cloud_find"):
        assert await finder.tick() is None
        assert finder.pending is not None                      # waits for one to come up
        clock.t += NO_FINDER_GRACE_S + 1
        assert await finder.tick() is None
    assert finder.pending is None and link.asked == [] and caplog.text == ""


async def test_the_cloud_localiser_never_gets_a_find():
    finder, link, clock, state = _finder()
    link.localiser_mode = "cloud"
    finder.want("no_saved_pose", None, "x")
    assert await finder.tick() is None and finder.pending is None and link.asked == []


async def test_off_asks_nothing():
    finder, link, clock, state = _finder(enabled=False)
    finder.want("no_saved_pose", None, "x")
    assert finder.pending is None


async def test_an_old_wish_is_dropped():
    finder, link, clock, state = _finder()
    link.finder_available = None   # the child has not said yet
    finder.want("no_saved_pose", None, "x")
    clock.t += PENDING_MAX_AGE_S + 1
    assert await finder.tick() is None and finder.pending is None


# --- the rate limit ---------------------------------------------------------------


async def test_automatic_finds_are_rate_limited_and_back_off():
    finder, link, clock, state = _finder(FakeLink([_result("refused", "poor_fit")] * 3))
    finder.want("lost", (1.0, 1.0, 0.0), "x")
    await finder.tick()
    finder.want("lost", (1.0, 1.0, 0.0), "x")
    assert await finder.tick() is None                    # within 30 s
    clock.t += FIND_MIN_INTERVAL_S
    assert (await finder.tick()).outcome == "refused"     # second
    finder.want("lost", (1.0, 1.0, 0.0), "x")
    clock.t += FIND_MIN_INTERVAL_S
    assert await finder.tick() is None                    # now 60 s
    clock.t += FIND_MIN_INTERVAL_S
    assert (await finder.tick()).outcome == "refused"
    assert len(link.asked) == 3


def test_the_backoff_caps_and_resets():
    policy = FindPolicy()
    for _ in range(20):
        policy.ran(0.0, placed=False)
    assert policy.interval == FIND_MAX_INTERVAL_S
    policy.ran(0.0, placed=True)
    assert policy.interval == FIND_MIN_INTERVAL_S and policy.wait_left(0.0) == FIND_MIN_INTERVAL_S
    policy.reset()
    assert policy.wait_left(0.0) == 0.0


# --- WHEN 3: lost ------------------------------------------------------------------


@pytest.mark.parametrize("source", ["check", "idle"])
async def test_a_check_that_finds_it_lost_searches_round_amcls_pose(source):
    finder, link, clock, state = _finder()
    link.last_pose = PoseSample(3.0, 4.0, 0.2, 0.5, 0.3, captured_at=clock.t)
    link.last_localisation = LocalisationVerdict(False, "lost (poor_fit)", clock.t, source)
    got = await finder.tick()
    assert got.placed and link.asked[0]["hint"] == (3.0, 4.0, 0.2) and link.asked[0]["whole_map"] is True
    assert state["found"] == ["lost"]


@pytest.mark.parametrize("source", ["placement", "restore", "cloud", "find", None])
async def test_other_bad_verdicts_ask_nothing(source):
    finder, link, clock, state = _finder()
    link.last_localisation = LocalisationVerdict(False, "x", clock.t, source)
    assert await finder.tick() is None and link.asked == []


async def test_a_link_error_is_logged_and_counted_as_a_try(caplog):
    finder, link, clock, state = _finder(FakeLink([NavLinkError("down")]))
    finder.want("no_saved_pose", None, "x")
    with caplog.at_level(logging.WARNING, logger="robot_bridge.cloud_find"):
        assert await finder.tick() is None
    assert "could not ask the 3-D map" in caplog.text and finder.policy.wait_left(clock.t) > 0


# --- WHEN 2: Set position -----------------------------------------------------------


async def test_place_near_is_local_bounded_and_not_rate_limited():
    finder, link, clock, state = _finder()
    finder.policy.ran(clock.t, placed=False)   # an automatic one just ran
    got = await finder.place_near(1.0, 2.0, 0.5, wait_s=20.0)
    assert got.placed
    assert link.asked == [{"hint": (1.0, 2.0, 0.5), "radius_m": 3.0, "whole_map": False, "wait_s": 7.0}]
    assert state["found"] == []   # Set position reports it itself


async def test_place_near_asks_nothing_while_walking_or_without_a_finder():
    finder, link, clock, state = _finder()
    state["goal"] = True
    assert await finder.place_near(1.0, 2.0, 0.5) is None
    state["goal"], link.finder_available = False, False
    assert await finder.place_near(1.0, 2.0, 0.5) is None
    assert link.asked == []


def test_built_only_with_nav_and_not_turned_off():
    class C:
        nav_cloud_find = True
    assert build_cloud_finder(C(), None, lambda: False, lambda: False) is None
    assert build_cloud_finder(C(), FakeLink(), lambda: False, lambda: False) is not None
    C.nav_cloud_find = False
    assert build_cloud_finder(C(), FakeLink(), lambda: False, lambda: False) is None
