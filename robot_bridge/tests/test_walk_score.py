"""The walk scorecard (walk_score.py): each number on simulated walks whose
right answer is known by construction."""
import math

import pytest

from walk_score import (IN_PLACE_WZ, ROUTE_CHANGE_M, SAMPLE_S, WalkScorer, route_departure)

HZ = 22.0


def straight_walk(scorer, t0=0.0, length=4.0, speed=0.4, y=0.0, heading=0.0, jitter=0.0):
    """Feed a straight walk along x at `speed`, poses and commands at 22 Hz."""
    n = int(length / speed * HZ)
    t = t0
    for i in range(n + 1):
        t = t0 + i / HZ
        wob = jitter * math.sin(i * 1.7)
        scorer.add_pose(speed * (t - t0), y + wob, heading + 10 * wob, t)
        scorer.add_command(speed, 0.0, t)
    return t


def test_nothing_recorded_scores_nothing():
    s = WalkScorer()
    assert s.end() is None
    s.begin(0.0)
    assert s.end() is None


def test_a_straight_walk_on_its_plan_scores_one_and_no_weave():
    s = WalkScorer()
    s.begin(0.0)
    s.add_plan([(0.0, 0.0), (2.0, 0.0), (4.0, 0.0)], 0.0)
    end = straight_walk(s)
    score = s.end()
    assert score.duration_s == pytest.approx(end, abs=1e-6)
    assert score.walked_m == pytest.approx(4.0, abs=SAMPLE_S * 0.4 + 0.01)
    assert score.plan_ratio == pytest.approx(1.0, abs=0.06)
    assert score.straight_ratio == pytest.approx(1.0, abs=0.06)
    assert score.heading_deg_per_m == pytest.approx(0.0, abs=1e-9)
    assert score.turn_in_place_s == 0.0
    assert (score.plans, score.route_changes) == (1, 0)


def test_jitter_while_standing_is_not_walking():
    s = WalkScorer()
    s.begin(0.0)
    for i in range(int(10 * HZ)):
        t = i / HZ
        s.add_pose(0.01 * math.sin(i), 0.01 * math.cos(i), 5 * math.sin(i), t)
    score = s.end()
    assert score.walked_m == 0.0
    assert score.heading_deg_per_m is None  # under 0.5 m walked: no per-metre figure


def test_a_weave_scores_heading_change_per_metre():
    # Heading swinging +-15 deg every second while walking 0.4 m/s along x.
    s = WalkScorer()
    s.begin(0.0)
    for i in range(int(10 * HZ) + 1):
        t = i / HZ
        heading = 15.0 if int(t) % 2 == 0 else -15.0
        s.add_pose(0.4 * t, 0.0, heading, t)
    score = s.end()
    # Ten swings of 30 deg over 4 m walked: 75 deg/m.
    assert score.heading_deg_per_m == pytest.approx(300.0 / 4.0, rel=0.2)


def test_turning_in_place_is_timed_from_the_commands():
    s = WalkScorer()
    s.begin(0.0)
    s.add_command(0.0, 0.5, 0.0)        # turn in place 3 s
    s.add_command(0.4, 0.1, 3.0)        # then walk 2 s (a curve, not in place)
    s.add_command(0.0, IN_PLACE_WZ / 2, 5.0)  # below the threshold: standing
    s.add_command(0.0, -0.3, 6.0)       # turn again, to the end
    s.add_pose(0.0, 0.0, 0.0, 8.0)
    score = s.end()
    assert score.turn_in_place_s == pytest.approx(3.0 + 2.0)
    assert score.duration_s == pytest.approx(8.0)
    assert score.turn_in_place_share == pytest.approx(5.0 / 8.0)


def test_a_replan_along_the_same_route_is_not_a_route_change():
    s = WalkScorer()
    s.begin(0.0)
    s.add_plan([(0.0, 0.0), (5.0, 0.0)], 0.0)
    s.add_plan([(1.0, 0.05), (5.0, 0.0)], 1.0)   # from further along, 5 cm off
    s.add_plan([(2.0, 0.2), (3.0, 0.3), (5.0, 0.0)], 2.0)  # a bend round a chair
    score = s.end()
    assert (score.plans, score.route_changes) == (3, 0)


def test_taking_another_aisle_is_a_route_change():
    s = WalkScorer()
    s.begin(0.0)
    s.add_plan([(0.0, 0.0), (5.0, 0.0)], 0.0)
    s.add_plan([(0.0, 0.0), (0.0, 1.5), (5.0, 1.5), (5.0, 0.0)], 1.0)
    s.add_plan([(0.0, 1.5), (5.0, 1.5), (5.0, 0.0)], 2.0)   # stays on the new route
    score = s.end()
    assert (score.plans, score.route_changes) == (3, 1)


def test_route_departure_is_the_worst_point():
    assert route_departure([(0, 0), (1, 0)], [(0, 0), (1, 0)]) == 0.0
    assert route_departure([(0, 0), (0.5, 0.7), (1, 0)], [(0, 0), (1, 0)]) == pytest.approx(0.7)
    assert route_departure([(0, 0), (0.5, 0.7), (1, 0)], [(0, 0), (1, 0)]) > ROUTE_CHANGE_M


def test_begin_drops_the_previous_goal():
    s = WalkScorer()
    s.begin(0.0)
    s.add_plan([(0.0, 0.0), (9.0, 0.0)], 0.0)
    straight_walk(s, length=2.0)
    s.begin(100.0)
    s.add_plan([(0.0, 0.0), (1.0, 0.0)], 100.0)
    score = s.end()
    assert score.plans == 1
    assert score.walked_m == 0.0
    assert score.first_plan_m == pytest.approx(1.0)


def test_non_finite_input_is_ignored():
    s = WalkScorer()
    s.begin(0.0)
    s.add_pose(float("nan"), 0.0, 0.0, 1.0)
    s.add_command(float("inf"), 0.0, 1.0)
    assert s.end() is None


def test_the_line_names_every_number():
    s = WalkScorer()
    s.begin(0.0)
    s.add_plan([(0.0, 0.0), (4.0, 0.0)], 0.0)
    straight_walk(s)
    line = s.end().line()
    for word in ("walked", "first plan", "straight", "heading change", "turning in place",
                 "plans 1", "route changes"):
        assert word in line, word


def test_the_score_says_how_far_from_the_goal_it_ended_and_how_long_it_spent_near_it():
    from walk_score import NEAR_GOAL_M, WalkScorer
    s = WalkScorer()
    s.begin(0.0)
    s.add_goal_distance(3.0, 0.0)
    s.add_goal_distance(NEAR_GOAL_M - 0.1, 10.0)      # near from t=10 ...
    s.add_goal_distance(0.4, 20.0)
    s.add_command(0.0, 0.0, 30.0)                     # ... to the last thing heard, t=30
    score = s.end()
    assert score.goal_left_m == 0.4
    assert score.near_goal_s == 20.0
    assert f"ended 0.40 m from the goal, 20.0 s within {NEAR_GOAL_M:g} m of it" in score.line()
    assert "goal_left_m" not in score.as_dict()      # the run log's schema is unchanged


def test_no_goal_distance_no_goal_words():
    from walk_score import WalkScorer
    s = WalkScorer()
    s.begin(0.0)
    s.add_command(0.0, 0.0, 1.0)
    score = s.end()
    assert score.goal_left_m is None and "from the goal" not in score.line()
