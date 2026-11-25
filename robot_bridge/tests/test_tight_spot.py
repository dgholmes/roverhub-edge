"""Choosing Nav2's controller live (tight_spot.py; nav_relay_process.py
CHOOSING THE CONTROLLER, 2026-11-24; THE RULE rewritten 2026-11-25): the decider's rule, the local
costmap's turn clearance, the route-ahead helpers (need to turn), the stall
window, the relay's discovery and publish policy, the line to the bridge and
the walk scorecard's share. The ROS half needs Nav2; what can be is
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
    FOLLOW_PATH,
    FOLLOW_PATH_TIGHT,
    HOLD_S,
    LETHAL,
    NEED_TURN_RAD,
    PROGRESS_MIN_M,
    PROGRESS_WINDOW_S,
    RELAX_S,
    TURN_LOOK_M,
    TURN_RADIUS_M,
    ControllerChoice,
    LocalGrid,
    Progress,
    TightSpot,
    heading_error,
    plugin_names,
    point_ahead,
    points_along,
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


# --- the route ahead: points along the path, the need to turn ------------------------

STRAIGHT = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]
# Along x for 1 m, then a right angle to +y.
CORNER = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]


def test_points_along_start_at_the_path_point_nearest_the_robot():
    # The robot 0.2 m beside the path at x = 0.5: arcs count from (0.5, 0).
    got = list(points_along(STRAIGHT, 0.5, 0.2, 0.3, 0.5, 0.1))
    assert [round(a, 6) for a, _ in got] == [0.3, 0.4, 0.5]
    assert got[0][1] == pytest.approx((0.8, 0.0))
    assert got[-1][1] == pytest.approx((1.0, 0.0))


def test_points_along_round_a_corner_and_to_the_paths_end():
    got = list(points_along(CORNER, 0.0, 0.0, 0.9, 5.0, 0.2))
    arcs = [round(a, 6) for a, _ in got]
    assert arcs == [0.9, 1.1, 1.3, 1.5, 1.7, 1.9, 2.0]   # the end, short of 5 m
    assert got[1][1] == pytest.approx((1.0, 0.1))
    assert got[-1][1] == pytest.approx((1.0, 1.0))


def test_points_along_a_path_ending_before_the_window_gives_nothing():
    assert list(points_along(STRAIGHT, 1.9, 0.0, 0.3, 3.0, 0.05)) == []
    assert list(points_along([], 0.0, 0.0, 0.3, 3.0, 0.05)) == []
    assert list(points_along([(0.0, 0.0)], 0.0, 0.0, 0.3, 3.0, 0.05)) == []
    with pytest.raises(ValueError):
        list(points_along(STRAIGHT, 0.0, 0.0, 0.3, 3.0, 0.0))


def test_point_ahead_is_the_ends_when_the_path_is_shorter():
    assert point_ahead(CORNER, 0.0, 0.0, 0.6) == pytest.approx((0.6, 0.0))
    assert point_ahead(CORNER, 0.8, 0.0, 0.6) == pytest.approx((1.0, 0.4))
    assert point_ahead(CORNER, 1.0, 0.9, 0.6) == pytest.approx((1.0, 1.0))
    assert point_ahead([], 0.0, 0.0, 0.6) is None


def test_the_need_to_turn_is_the_bearing_to_the_route_point_06_m_ahead():
    assert TURN_LOOK_M == 0.6 and NEED_TURN_RAD == 0.6
    # Facing along the path: no turn.
    assert heading_error(STRAIGHT, 0.0, 0.0, 0.0) == pytest.approx(0.0)
    # Facing back down it: half a turn.
    assert heading_error(STRAIGHT, 0.0, 0.0, math.pi) == pytest.approx(math.pi)
    # At the corner's foot, facing +x: the route point is 0.6 m up +y.
    assert heading_error(CORNER, 1.0, 0.0, 0.0) == pytest.approx(math.pi / 2)
    # 0.8 m along, the point is (1.0, 0.4): atan2(0.4, 0.2) = 63 deg.
    assert math.degrees(heading_error(CORNER, 0.8, 0.0, 0.0)) == pytest.approx(63.43, abs=0.01)
    # Wrapped: heading 350 deg vs a bearing of 10 deg is 20 deg.
    assert heading_error([(0.0, 0.0), (10.0, 1.763)], 0.0, 0.0, math.radians(350)) == \
        pytest.approx(math.radians(20), abs=1e-3)


def test_no_path_or_standing_on_its_end_is_no_need_to_turn():
    assert heading_error(None, 0.0, 0.0, 0.0) is None
    assert heading_error([], 0.0, 0.0, 0.0) is None
    assert heading_error(STRAIGHT, 2.0, 0.01, math.pi) is None


# --- the stall window --------------------------------------------------------------------


def test_progress_is_unknown_until_the_window_is_covered():
    p = Progress()
    assert PROGRESS_WINDOW_S == 2.0 and PROGRESS_MIN_M == 0.10
    assert p.moved(0.0) is None
    for i in range(10):                       # 0.0 .. 1.8 s at 5 Hz
        p.add(i * 0.2, 0.0, 0.0)
    assert p.moved(1.8) is None
    p.add(2.0, 0.0, 0.0)
    assert p.moved(2.0) == pytest.approx(0.0)


def test_progress_is_the_straight_line_over_the_last_two_seconds():
    p = Progress()
    for i in range(26):                       # 0 .. 5 s, 0.1 m/s along x
        p.add(i * 0.2, i * 0.02, 0.0)
    assert p.moved(5.0) == pytest.approx(0.2)
    # Jerking left-right on the spot: lots of motion, no progress.
    q = Progress()
    for i in range(26):
        q.add(i * 0.2, 0.0, 0.05 if i % 2 else -0.05)
    assert q.moved(5.0) == pytest.approx(0.0)


def test_progress_with_odom_gone_quiet_is_unknown_and_reset_forgets():
    p = Progress()
    for i in range(11):
        p.add(i * 0.2, 0.0, 0.0)
    assert p.moved(2.0) == pytest.approx(0.0)
    assert p.moved(4.1) is None               # the newest sample is over 2 s old
    p.reset()
    assert p.moved(2.0) is None


# --- the decider -----------------------------------------------------------------------

TURN = math.radians(60)        # a turn the robot has to make
STRAIGHT_ON = math.radians(10)


def held(d, start, clearance, heading, moved, stuck=False, ticks=4, dt=0.2):
    """`ticks` decide ticks from `start`, every `dt`; the last answer."""
    out = None
    for i in range(ticks):
        out = d.update(start + i * dt, clearance, heading, moved, stuck)
    return out


def test_no_room_and_a_turn_held_05_s_is_tight():
    d = TightSpot()
    assert HOLD_S == 0.5
    assert d.update(0.0, 0.40, TURN, None, False) is None
    assert d.update(0.2, 0.40, TURN, None, False) is None
    assert d.update(0.4, 0.40, TURN, None, False) is None
    assert not d.tight
    assert d.update(0.5, 0.40, TURN, None, False) == \
        (FOLLOW_PATH_TIGHT, "no room to turn: 0.40 m, needs to turn 60 deg")
    assert d.tight and d.name == FOLLOW_PATH_TIGHT


def test_no_room_and_a_stall_held_05_s_is_tight():
    d = TightSpot()
    assert held(d, 0.0, 0.31, None, 0.04, ticks=4) == \
        (FOLLOW_PATH_TIGHT, "no room to turn: 0.31 m, not getting anywhere (0.04 m in 2 s)")


def test_both_needs_are_named():
    d = TightSpot()
    assert held(d, 0.0, 0.31, TURN, 0.0) == \
        (FOLLOW_PATH_TIGHT, "no room to turn: 0.31 m, needs to turn 60 deg, "
                            "not getting anywhere (0.00 m in 2 s)")


def test_walking_straight_on_down_a_narrow_aisle_is_not_tight():
    # The 2026-11-25 point: no room to turn, but walking on along the route.
    d = TightSpot()
    for i in range(50):
        assert d.update(i * 0.2, 0.30, STRAIGHT_ON, 0.4, False) is None
    assert not d.tight
    # ...nor with the need to turn or the stall unknown.
    for i in range(50, 100):
        assert d.update(i * 0.2, 0.30, None, None, False) is None
    assert not d.tight


def test_a_turn_or_a_stall_with_room_to_turn_is_not_tight():
    d = TightSpot()
    for i in range(20):
        assert d.update(i * 0.2, 0.50, math.pi, 0.0, False) is None
        assert d.update(i * 0.2 + 0.1, None, math.pi, 0.0, False) is None
    assert d.update(5.0, TURN_RADIUS_M, math.pi, 0.0, False) is None
    assert not d.tight


def test_the_thresholds_are_strict():
    d = TightSpot()
    for i in range(10):
        assert d.update(i * 0.2, 0.30, NEED_TURN_RAD, PROGRESS_MIN_M, False) is None
    assert not d.tight


def test_a_break_restarts_the_hold():
    d = TightSpot()
    d.update(0.0, 0.30, TURN, None, False)
    d.update(0.2, 0.30, TURN, None, False)
    d.update(0.4, 0.30, STRAIGHT_ON, None, False)      # turned enough: a break
    assert d.update(0.6, 0.30, TURN, None, False) is None
    assert d.update(1.0, 0.30, TURN, None, False) is None
    assert d.update(1.1, 0.30, TURN, None, False) is not None


def test_a_stuck_walk_is_tight_at_once():
    d = TightSpot()
    assert d.update(0.0, None, None, None, True) == (FOLLOW_PATH_TIGHT, "stuck-recovery walk")


def test_relax_only_after_3_s_clear():
    d = TightSpot()
    held(d, 0.0, 0.30, TURN, None)                      # tight at 0.6 s
    assert d.tight
    assert d.update(0.8, None, None, None, False) is None     # clear from 0.8 s
    assert d.update(3.6, None, None, None, False) is None     # 2.8 s
    assert d.update(3.8, None, None, None, False) == (FOLLOW_PATH, "clear for 3 s")
    assert not d.tight
    assert RELAX_S == 3.0


def test_walking_on_once_tight_counts_as_clear():
    d = TightSpot()
    held(d, 0.0, 0.30, TURN, None)
    # Still beside the box, now facing along the route and walking.
    assert d.update(1.0, 0.30, STRAIGHT_ON, 0.3, False) is None
    assert d.update(3.9, 0.30, STRAIGHT_ON, 0.3, False) is None
    assert d.update(4.0, 0.30, STRAIGHT_ON, 0.3, False) == (FOLLOW_PATH, "clear for 3 s")


def test_a_flicker_restarts_the_relax_timer():
    d = TightSpot()
    held(d, 0.0, 0.30, TURN, None)                      # tight at 0.6 s
    d.update(0.8, None, None, None, False)              # clear from 0.8
    held(d, 2.6, 0.40, TURN, None, ticks=4)             # back, held 0.6 s
    assert d.update(3.4, None, None, None, False) is None     # clear from 3.4
    assert d.update(6.2, None, None, None, False) is None
    assert d.update(6.4, None, None, None, False) == (FOLLOW_PATH, "clear for 3 s")


def test_reset_walks_normally_again():
    d = TightSpot()
    held(d, 0.0, 0.30, TURN, None)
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
    c.choice.decide(1.0, 0.2, TURN, 0.0, True)            # a tight spot by every rule
    assert c.published == []
    assert c.choice.follow_controller_id() == FOLLOW_PATH
    assert c.lines == [{"controller": {"name": FOLLOW_PATH, "available": False,
                                       "why": "controller_server has FollowPath"}}]
    assert any("always FollowPath" in n for n in c.notes)
    # answered: not asked again while controller_server stays up
    assert not c.choice.should_ask(100.0, True)


def test_before_any_answer_nothing_is_published_and_routes_walk_normally():
    c = Choice()
    c.choice.decide(0.0, 0.2, TURN, 0.0, True)
    assert c.published == [] and c.lines == []
    assert c.choice.follow_controller_id() == FOLLOW_PATH


def test_discovery_publishes_once_then_on_change_only():
    c = Choice()
    c.choice.plugins([FOLLOW_PATH, FOLLOW_PATH_TIGHT])
    assert c.published == [FOLLOW_PATH]                   # once, after discovery
    assert c.choice.follow_controller_id() == FOLLOW_PATH_TIGHT
    c.choice.decide(0.0, None, None, None, False)
    c.choice.decide(0.2, None, None, None, False)
    assert c.published == [FOLLOW_PATH]
    c.choice.decide(0.4, 0.33, TURN, None, False)
    c.choice.decide(0.6, 0.32, TURN, None, False)
    assert c.published == [FOLLOW_PATH]                   # held 0.2 s of 0.5
    c.choice.decide(0.8, 0.31, TURN, None, False)
    c.choice.decide(1.0, 0.30, TURN, None, False)
    assert c.published == [FOLLOW_PATH, FOLLOW_PATH_TIGHT]
    assert c.lines[-1] == {"controller": {"name": FOLLOW_PATH_TIGHT, "available": True,
                                          "why": "no room to turn: 0.30 m, needs to turn 60 deg"}}
    assert c.notes[-1] == "controller FollowPathTight (no room to turn: 0.30 m, needs to turn 60 deg)"
    for i in range(20):
        c.choice.decide(1.2 + i * 0.2, None, None, None, False)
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
    c.choice.decide(1.0, 0.3, None, None, True)
    assert c.published[-1] == FOLLOW_PATH_TIGHT
    # controller_server goes: FollowPath is latched before a new navigator starts
    assert not c.choice.should_ask(2.0, False)
    assert c.published[-1] == FOLLOW_PATH
    assert c.choice.available is None
    assert c.choice.follow_controller_id() == FOLLOW_PATH
    c.choice.decide(2.2, 0.3, None, None, True)            # nothing chosen meanwhile
    assert c.published[-1] == FOLLOW_PATH
    # back: asked at once, and the choice said again
    assert c.choice.should_ask(3.0, True)
    n = len(c.published)
    c.choice.plugins([FOLLOW_PATH, FOLLOW_PATH_TIGHT])
    assert c.published[n:] == [FOLLOW_PATH]


def test_back_without_the_tight_controller_leaves_followpath_latched():
    c = Choice()
    c.choice.plugins([FOLLOW_PATH, FOLLOW_PATH_TIGHT])
    c.choice.decide(0.0, 0.3, None, None, True)
    assert c.published[-1] == FOLLOW_PATH_TIGHT
    c.choice.plugins([FOLLOW_PATH])                        # same server, new settings
    assert c.published[-1] == FOLLOW_PATH
    c.choice.decide(1.0, 0.3, None, None, True)
    assert c.published[-1] == FOLLOW_PATH


def test_release_latches_followpath_only_if_something_else_is_latched():
    c = Choice()
    c.choice.release()
    assert c.published == []
    c.choice.plugins([FOLLOW_PATH, FOLLOW_PATH_TIGHT])
    c.choice.decide(0.0, None, None, None, True)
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


def test_the_relay_discovers_by_controller_servers_parameter_service():
    assert tight_spot.CONTROLLER_PARAMS_SERVICE == "/controller_server/get_parameters"
    assert tight_spot.CONTROLLER_PLUGINS_PARAM == "controller_plugins"
    assert "node.create_client(GetParameters, CONTROLLER_PARAMS_SERVICE" in SOURCE
    assert "controllers.should_ask(now, params_client.service_is_ready())" in SOURCE
    # The decide tick does nothing at all without a tight controller.
    assert "if not controllers.available:\n                return" in SOURCE
    assert "controllers.release()" in SOURCE


def test_the_speed_cap_trigger_is_gone_from_the_rule_and_the_relay():
    # 2026-11-25: speed_cap's x0.4 kept the tight controller on for 65-90 % of
    # Pictlab's legs. Nothing reads /speed_limit any more.
    for name in ("speed_cap_tight", "CAP_TIGHT_PERCENT", "CAP_TIGHT_S", "SPEED_LIMIT_MAX_AGE_S"):
        assert not hasattr(tight_spot, name), name
    assert not hasattr(relay, "SPEED_LIMIT_TOPIC")
    assert "SpeedLimit" not in SOURCE
    assert 'state["speed_limit"]' not in SOURCE


def test_the_decide_tick_feeds_the_stall_and_the_need_to_turn():
    assert "controllers.decide(now, clearance, heading, moved, stuck)" in SOURCE
    # The stall: odom -> base_link, forgotten on every goal change.
    assert "odom = latest_pose(ODOM_FRAME, BASE_FRAME)" in SOURCE
    assert 'if active != progress_goal["token"]:\n                progress.reset()' in SOURCE
    # The need to turn: the followed path against map -> base_link, looked up
    # only with something inside the turn circle.
    assert "heading = need_to_turn() if clearance is not None and active is not None else None" in SOURCE
    assert "robot = latest_pose(MAP_FRAME, BASE_FRAME)" in SOURCE
    assert "return heading_error(current[1], robot[0], robot[1], robot[2])" in SOURCE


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
