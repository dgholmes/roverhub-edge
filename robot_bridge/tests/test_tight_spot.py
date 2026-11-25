"""Choosing Nav2's controller live (tight_spot.py; nav_relay_process.py
CHOOSING THE CONTROLLER, 2026-11-24): the decider's rule, the local costmap's
turn clearance, the relay's discovery and publish policy, the line to the
bridge and the walk scorecard's share. The ROS half needs Nav2; what can be is
pinned in the source."""
import logging
import math
import pathlib
from types import SimpleNamespace

import pytest

import nav_relay_process as relay
import route_options
import tight_spot
from nav_link import ControllerReport
from test_nav_link import Clock, make, settle
from test_nav_supervisor import rig  # noqa: F401 -- the fixture
from tight_spot import (
    CAP_TIGHT_S,
    FOLLOW_PATH,
    FOLLOW_PATH_TIGHT,
    LETHAL,
    RELAX_S,
    TURN_RADIUS_M,
    ControllerChoice,
    LocalGrid,
    TightSpot,
    plugin_names,
    speed_cap_tight,
)
from walk_score import WalkScorer

SOURCE = pathlib.Path(relay.__file__).read_text(encoding="utf-8")


# --- the turn circle -------------------------------------------------------------------


def test_the_turn_circle_is_the_footprints_swept_circle_plus_padding():
    assert TURN_RADIUS_M == pytest.approx(math.hypot(0.38, 0.186) + 0.025, abs=1e-3)
    assert TURN_RADIUS_M == 0.448
    # The same circle route_options judges an opening by.
    assert TURN_RADIUS_M == route_options.TURN_RADIUS_M
    assert LETHAL == route_options.LETHAL


def grid_with(cells, size=120, res=0.05, origin=(-3.0, -3.0, 0.0)):
    """A size x size grid at `res`, free but for LETHAL at (col, row) cells.
    With the defaults, cell (col, row) has its centre at
    ((col + 0.5) * 0.05 - 3, (row + 0.5) * 0.05 - 3): cell (60, 60) is centred
    on (0.025, 0.025)."""
    data = [0] * (size * size)
    for col, row in cells:
        data[row * size + col] = LETHAL
    return LocalGrid(data, size, size, res, origin)


ROBOT = (0.025, 0.025)  # cell (60, 60)'s centre


def test_a_lethal_cell_040_m_away_is_inside_the_turn_circle_and_050_m_is_not():
    near = grid_with([(68, 60)])                    # centre 0.40 m ahead
    assert near.nearest_lethal(*ROBOT, TURN_RADIUS_M) == pytest.approx(0.40, abs=1e-9)
    far = grid_with([(70, 60)])                     # centre 0.50 m ahead
    assert far.nearest_lethal(*ROBOT, TURN_RADIUS_M) is None
    beside = grid_with([(60, 69)])                  # 0.45 m to the side: just outside
    assert beside.nearest_lethal(*ROBOT, TURN_RADIUS_M) is None
    assert grid_with([(60, 68)]).nearest_lethal(*ROBOT, TURN_RADIUS_M) == pytest.approx(0.40, abs=1e-9)


def test_the_nearest_of_several_and_only_lethal_counts():
    grid = grid_with([(66, 60), (54, 62)])          # 0.30 m ahead; (-0.30, 0.10) behind
    grid.cells[60 * 120 + 62] = 99                  # 0.10 m ahead, inscribed: not a thing
    d = grid.nearest_lethal(*ROBOT, TURN_RADIUS_M)
    assert d == pytest.approx(0.30, abs=1e-9)


def test_a_rotated_origin_and_the_grid_edge():
    # Grid rotated 90 deg: its x axis is the frame's y.
    grid = LocalGrid([0] * 100, 10, 10, 0.1, (0.0, 0.0, math.pi / 2))
    grid.cells[0 * 10 + 3] = LETHAL  # col 3, row 0: grid (0.35, 0.05) -> frame (-0.05, 0.35)
    assert grid.nearest_lethal(-0.05, 0.35, 0.1) == pytest.approx(0.0, abs=1e-9)
    # A robot off the grid's corner looks only at the cells there are.
    assert grid.nearest_lethal(5.0, 5.0, TURN_RADIUS_M) is None


def test_updates_overwrite_their_rectangle_and_one_that_does_not_fit_is_skipped():
    grid = LocalGrid([0] * 16, 4, 4, 0.1, (0.0, 0.0, 0.0))
    assert grid.apply_update(1, 1, 2, 2, [LETHAL, 0, 0, LETHAL])
    assert list(grid.cells) == [0, 0, 0, 0,
                                0, LETHAL, 0, 0,
                                0, 0, LETHAL, 0,
                                0, 0, 0, 0]
    assert not grid.apply_update(3, 3, 2, 2, [0] * 4)
    assert not grid.apply_update(0, 0, 2, 2, [0] * 3)
    with pytest.raises(ValueError):
        LocalGrid([0] * 15, 4, 4, 0.1, (0.0, 0.0, 0.0))


# --- the speed cap ---------------------------------------------------------------------


def test_speed_cap_is_tight_only_at_the_creeping_cap_and_while_fresh():
    assert speed_cap_tight((True, 40.0, 10.0), 10.5)
    assert speed_cap_tight((True, 25.0, 10.0), 10.5)
    assert not speed_cap_tight((True, 0.0, 10.0), 10.5)      # 0 = no limit
    assert not speed_cap_tight((True, 60.0, 10.0), 10.5)
    assert not speed_cap_tight((False, 0.2, 10.0), 10.5)     # absolute: not speed_cap's
    assert not speed_cap_tight((True, 40.0, 10.0), 10.0 + tight_spot.SPEED_LIMIT_MAX_AGE_S + 0.1)
    assert not speed_cap_tight(None, 10.0)


# --- the decider -----------------------------------------------------------------------


def test_lethal_at_040_is_tight_at_once_and_050_is_not():
    d = TightSpot()
    assert d.update(0.0, 0.50, False, False) is None
    assert not d.tight
    assert d.update(0.2, 0.40, False, False) == (FOLLOW_PATH_TIGHT, "no room to turn: 0.40 m")
    assert d.tight and d.name == FOLLOW_PATH_TIGHT


def test_a_clearance_at_the_radius_or_beyond_is_room_to_turn():
    d = TightSpot()
    assert d.update(0.0, TURN_RADIUS_M, False, False) is None
    assert d.update(0.1, 0.50, False, False) is None
    assert not d.tight


def test_the_cap_held_15_s_is_not_tight_and_21_s_is():
    d = TightSpot()
    for i in range(8):                      # 0.0 .. 1.4 s at 5 Hz
        assert d.update(i * 0.2, None, True, False) is None
    assert d.update(1.5, None, True, False) is None
    assert not d.tight
    assert d.update(2.1, None, True, False) is not None
    assert d.tight and d.reason.startswith("creeping: speed cap 40 %")


def test_a_cap_that_lifts_starts_its_timer_again():
    d = TightSpot()
    d.update(0.0, None, True, False)
    d.update(1.8, None, False, False)       # lifted just short of 2 s
    d.update(2.0, None, True, False)
    assert d.update(3.9, None, True, False) is None
    assert d.update(4.0, None, True, False) is not None
    assert CAP_TIGHT_S == 2.0


def test_a_stuck_walk_is_tight_at_once():
    d = TightSpot()
    assert d.update(0.0, None, False, True) == (FOLLOW_PATH_TIGHT, "stuck-recovery walk")


def test_relax_only_after_3_s_clear():
    d = TightSpot()
    d.update(0.0, 0.30, False, False)
    assert d.update(0.2, None, False, False) is None     # clear from 0.2 s
    assert d.update(3.0, None, False, False) is None     # 2.8 s
    assert d.update(3.2, None, False, False) == (FOLLOW_PATH, "clear for 3 s")
    assert not d.tight
    assert RELAX_S == 3.0


def test_a_flicker_restarts_the_relax_timer():
    d = TightSpot()
    d.update(0.0, 0.30, False, False)
    d.update(0.2, None, False, False)                     # clear from 0.2
    d.update(2.8, 0.40, False, False)                     # back inside the circle
    assert d.update(3.4, None, False, False) is None      # clear from 3.4
    assert d.update(6.2, None, False, False) is None
    assert d.update(6.4, None, False, False) == (FOLLOW_PATH, "clear for 3 s")


def test_reset_walks_normally_again():
    d = TightSpot()
    d.update(0.0, 0.30, False, False)
    d.reset()
    assert not d.tight and d.name == FOLLOW_PATH


# --- the relay's discovery and publish policy ---------------------------------------


class Choice:
    def __init__(self):
        self.published, self.lines, self.notes = [], [], []
        self.choice = ControllerChoice(self.published.append, self.lines.append, self.notes.append)


def test_without_the_tight_controller_nothing_is_ever_published():
    c = Choice()
    assert c.choice.should_ask(0.0, True)
    c.choice.plugins([FOLLOW_PATH])
    assert c.choice.available is False
    c.choice.decide(1.0, 0.2, True, True)                 # a tight spot by every rule
    assert c.published == []
    assert c.choice.follow_controller_id() == FOLLOW_PATH
    assert c.lines == [{"controller": {"name": FOLLOW_PATH, "available": False,
                                       "why": "controller_server has FollowPath"}}]
    assert any("always FollowPath" in n for n in c.notes)
    # answered: not asked again while controller_server stays up
    assert not c.choice.should_ask(100.0, True)


def test_before_any_answer_nothing_is_published_and_routes_walk_normally():
    c = Choice()
    c.choice.decide(0.0, 0.2, False, True)
    assert c.published == [] and c.lines == []
    assert c.choice.follow_controller_id() == FOLLOW_PATH


def test_discovery_publishes_once_then_on_change_only():
    c = Choice()
    c.choice.plugins([FOLLOW_PATH, FOLLOW_PATH_TIGHT])
    assert c.published == [FOLLOW_PATH]                   # once, after discovery
    assert c.choice.follow_controller_id() == FOLLOW_PATH_TIGHT
    c.choice.decide(0.0, None, False, False)
    c.choice.decide(0.2, None, False, False)
    assert c.published == [FOLLOW_PATH]
    c.choice.decide(0.4, 0.31, False, False)
    c.choice.decide(0.6, 0.30, False, False)
    assert c.published == [FOLLOW_PATH, FOLLOW_PATH_TIGHT]
    assert c.lines[-1] == {"controller": {"name": FOLLOW_PATH_TIGHT, "available": True,
                                          "why": "no room to turn: 0.31 m"}}
    assert c.notes[-1] == "controller FollowPathTight (no room to turn: 0.31 m)"
    for i in range(20):
        c.choice.decide(0.8 + i * 0.2, None, False, False)
    assert c.published == [FOLLOW_PATH, FOLLOW_PATH_TIGHT, FOLLOW_PATH]
    assert c.notes[-1] == "controller FollowPath (clear for 3 s)"


def test_asked_as_soon_as_up_then_every_10_s_until_answered():
    c = Choice()
    assert not c.choice.should_ask(0.0, False)
    assert c.choice.should_ask(1.0, True)
    assert not c.choice.should_ask(2.0, True)             # still waiting on that ask
    assert not c.choice.should_ask(10.9, True)
    assert c.choice.should_ask(11.0, True)                 # unanswered: asked again


def test_a_nav_stack_restart_latches_followpath_then_asks_again():
    c = Choice()
    c.choice.should_ask(0.0, True)
    c.choice.plugins([FOLLOW_PATH, FOLLOW_PATH_TIGHT])
    c.choice.decide(1.0, 0.3, False, False)
    assert c.published[-1] == FOLLOW_PATH_TIGHT
    # controller_server goes: FollowPath is latched before a new navigator starts
    assert not c.choice.should_ask(2.0, False)
    assert c.published[-1] == FOLLOW_PATH
    assert c.choice.available is None
    assert c.choice.follow_controller_id() == FOLLOW_PATH
    c.choice.decide(2.2, 0.3, False, False)                # nothing chosen meanwhile
    assert c.published[-1] == FOLLOW_PATH
    # back: asked at once, and the choice said again
    assert c.choice.should_ask(3.0, True)
    n = len(c.published)
    c.choice.plugins([FOLLOW_PATH, FOLLOW_PATH_TIGHT])
    assert c.published[n:] == [FOLLOW_PATH]


def test_back_without_the_tight_controller_leaves_followpath_latched():
    c = Choice()
    c.choice.plugins([FOLLOW_PATH, FOLLOW_PATH_TIGHT])
    c.choice.decide(0.0, 0.3, False, False)
    c.choice.plugins([FOLLOW_PATH])                        # same server, new settings
    assert c.published[-1] == FOLLOW_PATH
    c.choice.decide(1.0, 0.3, False, True)
    assert c.published[-1] == FOLLOW_PATH


def test_release_latches_followpath_only_if_something_else_is_latched():
    c = Choice()
    c.choice.release()
    assert c.published == []
    c.choice.plugins([FOLLOW_PATH, FOLLOW_PATH_TIGHT])
    c.choice.decide(0.0, None, False, True)
    c.choice.release()
    assert c.published[-1] == FOLLOW_PATH


def test_a_failed_publish_is_an_error_line_and_changes_nothing():
    lines = []

    def boom(_name):
        raise RuntimeError("no context")

    choice = ControllerChoice(boom, lines.append, lambda _t: None)
    choice.plugins([FOLLOW_PATH, FOLLOW_PATH_TIGHT])
    assert "error" in lines[0] and choice.published is None


def test_plugin_names_from_a_get_parameters_answer():
    assert plugin_names([SimpleNamespace(type=9, string_array_value=["FollowPath", "FollowPathTight"])]) == \
        ["FollowPath", "FollowPathTight"]
    assert plugin_names([SimpleNamespace(type=0, string_array_value=[])]) == []   # not set
    assert plugin_names([]) == []


# --- pinned in the ROS half ------------------------------------------------------------


def test_the_selector_is_published_as_humbles_controller_selector_subscribes():
    assert tight_spot.CONTROLLER_SELECTOR_TOPIC == "/controller_selector"
    assert ("selector_pub = node.create_publisher(String, CONTROLLER_SELECTOR_TOPIC, QoSProfile(\n"
            "        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))"
            ) in SOURCE
    assert "from std_msgs.msg import String" in SOURCE


def test_route_walks_ask_for_the_tight_controller_when_it_exists():
    assert "request.controller_id = controllers.follow_controller_id()" in SOURCE
    assert "request.controller_id = FOLLOW_CONTROLLER_ID" not in SOURCE
    assert 'state["follow_token"] = token' in SOURCE


def test_the_relay_discovers_by_controller_servers_parameter_service_and_speed_limit():
    assert tight_spot.CONTROLLER_PARAMS_SERVICE == "/controller_server/get_parameters"
    assert tight_spot.CONTROLLER_PLUGINS_PARAM == "controller_plugins"
    assert "node.create_client(GetParameters, CONTROLLER_PARAMS_SERVICE" in SOURCE
    assert "controllers.should_ask(now, params_client.service_is_ready())" in SOURCE
    assert relay.SPEED_LIMIT_TOPIC == "/speed_limit"
    assert "node.create_subscription(SpeedLimit, SPEED_LIMIT_TOPIC, on_speed_limit" in SOURCE
    # The decide tick does nothing at all without a tight controller.
    assert "if not controllers.available:\n                return" in SOURCE
    assert "controllers.release()" in SOURCE


def test_the_speed_cap_topic_matches_nav_stack():
    yaml_text = (pathlib.Path(relay.__file__).resolve().parents[1] / "nav_stack" / "config"
                 / "nav2_quad.yaml").read_text(encoding="utf-8")
    assert "speed_limit_topic: /speed_limit" in yaml_text
    assert "speed_limit_percent: 40.0" in yaml_text


# --- the bridge's side ---------------------------------------------------------------


async def test_the_link_keeps_the_latest_controller_line():
    clock = Clock(5.0)
    link, proc = await make(clock=clock)
    assert link.last_controller is None
    proc.say({"controller": {"name": "FollowPathTight", "available": True, "why": "stuck-recovery walk"}})
    await settle()
    assert link.last_controller == ControllerReport("FollowPathTight", True, "stuck-recovery walk", 5.0)
    assert link.last_controller.tight is True
    proc.say({"controller": {"name": "FollowPath", "available": False, "why": None}})
    await settle()
    assert link.last_controller.tight is None
    proc.say({"controller": {"name": "Sideways", "available": True, "why": None}})
    proc.say({"controller": {"name": "FollowPath", "available": "yes", "why": None}})
    await settle()
    assert link.last_controller.name == "FollowPath"          # both skipped
    await link.close()


def test_the_scorecard_counts_time_on_the_tight_controller():
    s = WalkScorer()
    s.begin(0.0)
    for i in range(101):                      # 10 s at 10 Hz, tight from 4 s to 6 s
        t = i * 0.1
        s.add_command(0.4, 0.0, t)
        s.add_controller(4.0 <= t < 6.0 - 1e-9, t)
    score = s.end()
    assert score.tight_s == pytest.approx(2.0, abs=1e-6)
    assert score.line().endswith("tight controller 2.0 s (20 %)")


def test_the_scorecard_says_nothing_without_a_tight_controller():
    s = WalkScorer()
    s.begin(0.0)
    for i in range(11):
        s.add_command(0.4, 0.0, i * 0.1)
        s.add_controller(None, i * 0.1)
    score = s.end()
    assert score.tight_s is None
    assert "tight controller" not in score.line()


def test_the_last_controller_runs_to_the_end():
    s = WalkScorer()
    s.begin(0.0)
    s.add_controller(False, 0.0)
    s.add_controller(True, 1.0)
    s.add_command(0.0, 0.0, 3.5)
    assert s.end().tight_s == pytest.approx(2.5)


async def test_the_supervisor_feeds_the_scorecard_the_links_controller(rig, caplog):  # noqa: F811
    from test_nav_supervisor_walk_score import score_lines, tick

    r = rig()
    r.clock.t = 1.0
    r.sup.arm()
    for i in range(21):                       # 2 s, tight for the second half
        r.clock.t = 1.0 + i * 0.1
        r.link.last_controller = ControllerReport(
            FOLLOW_PATH_TIGHT if i >= 10 else FOLLOW_PATH, True, None, r.clock.t)
        await tick(r)
    with caplog.at_level(logging.INFO, logger="robot_bridge.nav_supervisor"):
        r.sup.disarm()
    (line,) = score_lines(caplog)
    assert "tight controller 1.0 s (50 %)" in line
