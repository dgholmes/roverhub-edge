"""The robot's size, its stopping distance and the map's unknown space, as Nav2 sees them.

Three defects these pin (2026-11-10, before the first supervised walk):

  * The planner accepted unknown cells. The survey marks a cell free only where
    floor returns landed, so unknown means never seen -- and a drop is never
    seen, because the lidar cannot see one.
  * robot_radius 0.35 with inflation_radius 0.55 left 0.20 m of graded cost
    beyond the body, while the comment claimed 0.55.
  * The collision monitor's stop zone was a 0.75 m circle from the centre:
    shorter than nose + worst coast at cruise (0.325 + 0.45 = 0.78 m), and as a
    circle it also stopped the robot in every 0.9 m doorway.

Every number is read from nav2_quad.yaml and from the measurement constants
below, never written twice, so a retune that breaks a relationship fails here.
"""
import ast
import importlib.util
import math
from pathlib import Path

import pytest
import yaml

NAV_STACK = Path(__file__).resolve().parents[1]
PARAMS = NAV_STACK / "config" / "nav2_quad.yaml"
JOY_MAPPING = NAV_STACK.parent / "robot_bridge" / "joy_mapping.py"

# The body (0.65 x 0.35 m, base_link at its centre) and the worst measured stop
# after the last command (2026-11-09: mean 738 ms, worst 891 ms).
BODY_LENGTH = 0.65
BODY_WIDTH = 0.35
NOSE = BODY_LENGTH / 2
HALF_WIDTH = BODY_WIDTH / 2
CIRCUMSCRIBED = math.hypot(NOSE, HALF_WIDTH)
WORST_STOP_S = 0.891
DOORWAY_HALF_WIDTH = 0.45   # a 0.9 m doorway
# Each zone's front must clear its requirement by at least this much: the
# monitor's own latency and the scans' rate are unmeasured, and a zone that
# meets its bound to the millimetre has no room for either.
MIN_FRONT_MARGIN = 0.05


def _load_joy_mapping():
    spec = importlib.util.spec_from_file_location("joy_mapping_zones", JOY_MAPPING)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


joy = _load_joy_mapping()
FORWARD_FLOOR = joy.FORWARD_CURVE[0][1]
TURN_FLOOR = joy.TURN_CURVE[0][1]


@pytest.fixture(scope="module")
def params():
    return yaml.safe_load(PARAMS.read_text(encoding="utf-8"))


def costmap(params, name):
    return params[name][name]["ros__parameters"]


def rpp(params):
    return params["controller_server"]["ros__parameters"]["FollowPath"]


def cruise(params):
    return rpp(params)["desired_linear_vel"]


def monitor(params):
    return params["collision_monitor"]["ros__parameters"]


def polygon(params, name):
    """(x_min, x_max, y_min, y_max) of a collision-monitor polygon."""
    zone = monitor(params)[name]
    assert zone["type"] == "polygon", name
    pts = zone["points"]
    assert len(pts) % 2 == 0 and len(pts) >= 6, name     # Humble: flat [x1, y1, x2, y2, ...]
    xs, ys = pts[0::2], pts[1::2]
    return min(xs), max(xs), min(ys), max(ys)


def footprint(params):
    # Nav2 takes the footprint as a string holding a list of [x, y] pairs.
    return ast.literal_eval(costmap(params, "local_costmap")["footprint"])


# ---- unknown space ----------------------------------------------------------

def test_the_planner_refuses_unknown_space(params):
    grid = params["planner_server"]["ros__parameters"]["GridBased"]
    assert grid["allow_unknown"] is False


def test_the_global_costmap_keeps_unknown_as_unknown(params):
    # Without this every unknown cell would read as free, and allow_unknown
    # false would refuse nothing.
    assert costmap(params, "global_costmap")["track_unknown_space"] is True


def test_the_global_costmap_has_no_live_obstacle_layer(params):
    # In nav2_quad.yaml ALONE (obstacle_cloud:=false). The old layer's clearing
    # rays turned the static map's unknown cells free, and its only source was
    # a torso-height scan. The live layers that came back live in
    # config/obstacle_cloud.yaml, with the grid served unknown-as-occupied:
    # tests/test_global_live_layer.py.
    gc = costmap(params, "global_costmap")
    assert gc["plugins"] == ["static_layer", "inflation_layer"]
    assert "obstacle_layer" not in gc
    assert not any(isinstance(v, dict) and "observation_sources" in v for v in gc.values())


def test_the_local_costmap_still_sees_all_three_scans(params):
    lc = costmap(params, "local_costmap")
    assert "obstacle_layer" in lc["plugins"]
    assert lc["obstacle_layer"]["observation_sources"].split() == ["front", "back", "lidar"]


# ---- footprint and inflation -------------------------------------------------

def test_the_local_footprint_is_the_body_centred_on_base_link(params):
    pts = footprint(params)
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    assert max(xs) - min(xs) == pytest.approx(BODY_LENGTH)
    assert max(ys) - min(ys) == pytest.approx(BODY_WIDTH)
    assert max(xs) + min(xs) == pytest.approx(0.0)
    assert max(ys) + min(ys) == pytest.approx(0.0)


def test_the_local_costmap_has_a_footprint_and_no_radius(params):
    # Given a footprint, costmap_2d ignores robot_radius; a leftover radius
    # would only mislead whoever reads the file next.
    assert "footprint" in costmap(params, "local_costmap")
    assert "robot_radius" not in costmap(params, "local_costmap")


def test_the_planner_plans_for_the_body_not_the_circle_it_turns_in(params):
    # A 0.74 m circle (the body turning on the spot) left 1.9 m2 of the PICT
    # office's 135.6 m2 plannable from where rover-jetson stood (2026-11-11):
    # its aisles are 0.6-0.8 m. The body with a margin left 80 m2. The planner
    # plans for the body; turning room is the controller's and the collision
    # monitor's to check where the robot actually turns.
    gc = costmap(params, "global_costmap")
    assert "robot_radius" not in gc
    assert ast.literal_eval(gc["footprint"]) == footprint(params)
    assert 0.0 < gc["footprint_padding"] <= 0.05


@pytest.mark.parametrize("name", ["local_costmap", "global_costmap"])
def test_inflation_reaches_well_past_the_body(params, name):
    inflation = costmap(params, name)["inflation_layer"]["inflation_radius"]
    assert 0.6 <= inflation <= 0.9
    assert inflation > CIRCUMSCRIBED


def test_both_costmaps_inflate_alike(params):
    local = costmap(params, "local_costmap")["inflation_layer"]
    glob = costmap(params, "global_costmap")["inflation_layer"]
    assert local["inflation_radius"] == glob["inflation_radius"]
    assert local["cost_scaling_factor"] == glob["cost_scaling_factor"]


def test_rpp_reads_obstacle_distance_with_the_local_costmaps_decay(params):
    # RPP turns a cell's cost back into a distance with this factor; if it does
    # not match the inflation layer's, its cost-regulated slowdown is computed
    # at the wrong distance.
    local = costmap(params, "local_costmap")["inflation_layer"]
    assert rpp(params)["inflation_cost_scaling_factor"] == local["cost_scaling_factor"]


# ---- the collision monitor's stop and slow-down zones ------------------------

def test_the_monitor_has_a_stop_zone_and_a_slow_zone(params):
    cm = monitor(params)
    assert cm["polygons"] == ["stop_zone", "slow_zone"]
    assert cm["stop_zone"]["action_type"] == "stop"
    assert cm["slow_zone"]["action_type"] == "slowdown"


def test_the_stop_zone_reaches_past_the_worst_coast_at_cruise(params):
    _, front, _, _ = polygon(params, "stop_zone")
    assert front >= NOSE + cruise(params) * WORST_STOP_S + MIN_FRONT_MARGIN


def test_the_slow_zone_leaves_a_whole_stopping_distance_before_the_stop_zone(params):
    _, stop_front, _, _ = polygon(params, "stop_zone")
    _, slow_front, _, _ = polygon(params, "slow_zone")
    assert slow_front >= stop_front + cruise(params) * WORST_STOP_S + MIN_FRONT_MARGIN


def test_the_stop_zone_covers_the_tail(params):
    # Nav2 never reverses here, but a turn in place sweeps the tail.
    rear, _, _, _ = polygon(params, "stop_zone")
    assert rear <= -NOSE


def test_the_slow_zone_contains_the_stop_zone(params):
    sx0, sx1, sy0, sy1 = polygon(params, "stop_zone")
    wx0, wx1, wy0, wy1 = polygon(params, "slow_zone")
    assert wx0 <= sx0 and wx1 >= sx1 and wy0 <= sy0 and wy1 >= sy1


def test_the_stop_zone_is_wider_than_the_body_and_fits_a_doorway(params):
    _, _, y0, y1 = polygon(params, "stop_zone")
    for half in (-y0, y1):
        assert HALF_WIDTH <= half < DOORWAY_HALF_WIDTH


def test_slowing_down_never_asks_below_the_forward_floor(params):
    # joy_mapping jumps any smaller forward request up to its floor, so a
    # slowdown below it would be a lie: the robot would walk at the floor.
    ratio = monitor(params)["slow_zone"]["slowdown_ratio"]
    assert 0.0 < ratio < 1.0
    assert ratio * cruise(params) >= FORWARD_FLOOR
    # And for the slowest forward speed RPP asks for while moving.
    p = rpp(params)
    slowest = min(p["min_approach_linear_velocity"], p["regulated_linear_scaling_min_speed"])
    assert ratio * slowest >= FORWARD_FLOOR


def test_slowing_down_a_turn_to_heading_stays_above_the_turn_floor(params):
    ratio = monitor(params)["slow_zone"]["slowdown_ratio"]
    assert ratio * rpp(params)["rotate_to_heading_angular_vel"] >= TURN_FLOOR


@pytest.mark.parametrize("name", ["stop_zone", "slow_zone"])
def test_every_zone_spells_its_trigger_for_humble_and_later(params, name):
    # Humble: max_points (act on MORE than this many); later: min_points (AT
    # LEAST this many). Same threshold, both spellings.
    zone = monitor(params)[name]
    assert zone["max_points"] + 1 == zone["min_points"]


@pytest.mark.parametrize("name", ["stop_zone", "slow_zone"])
def test_every_zone_is_drawn(params, name):
    zone = monitor(params)[name]
    assert zone["visualize"] is True
    assert zone["polygon_pub_topic"]


def test_the_zones_are_fed_by_the_restamped_robot_scans(params):
    cm = monitor(params)
    assert cm["observation_sources"] == ["front", "back"]
    assert {cm["front"]["topic"], cm["back"]["topic"]} == {"/front_scan_now", "/back_scan_now"}


# Dobot's spec for the point-leg robot: 761 x 372 mm standing.
SPEC_HALF_WIDTH = 0.372 / 2


def test_the_stop_zone_sides_are_close_to_the_real_body(params):
    """+-0.30 froze every walk between the office desks (2026-11-12): a desk
    corner 0.25-0.30 m off the centre line stopped a robot that would have
    passed it. The sides sit just outside the real half-width."""
    _, _, y0, y1 = polygon(params, "stop_zone")
    for half in (-y0, y1):
        assert SPEC_HALF_WIDTH + 0.04 <= half <= SPEC_HALF_WIDTH + 0.07
