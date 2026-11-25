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

And two from 2026-11-12, in the office: the footprint was smaller than the
robot (0.65 x 0.35 against Dobot's 761 x 372 mm), and the stop rectangle that
replaced the circle froze the robot beside desk corners it would have passed --
a stop zeroes rotation too, so it could not steer away. The monitor now
projects the body along the commanded motion (`approach`) instead; and steep
inflation keeps NavFn's routes in the middle of the
office's narrow aisles (since 2026-11-25 the global costmap's alone: the
local one, which the controller reads, is narrower, so MPPI stops strafing to
centre itself in a 1.2 m gap). A small stop box ahead of the nose followed the same
way on 2026-11-23 (it froze the robot facing a pillar); the creep it stopped is
now stopped by the bridge dropping Nav2's smallest forward asks. And on
2026-11-24 the monitor's slow zone (x0.4 after the controller) became a speed
cap the controller plans under (speed_cap, nav_stack/speed_cap.py): the x0.4
had put MPPI's ~0.1 m/s corridor asks under that drop and stood the robot
still. Same rectangle, now the cap's.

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
MPPI = NAV_STACK / "config" / "controller_mppi.yaml"
JOY_MAPPING = NAV_STACK.parent / "robot_bridge" / "joy_mapping.py"

# The body -- Dobot's spec for the point-leg robot standing, 761 x 372 mm,
# base_link at its centre -- and the worst measured stop after the last command
# (2026-11-09: mean 738 ms, worst 891 ms).
BODY_LENGTH = 0.76
BODY_WIDTH = 0.372
NOSE = BODY_LENGTH / 2
HALF_WIDTH = BODY_WIDTH / 2
CIRCUMSCRIBED = math.hypot(NOSE, HALF_WIDTH)
WORST_STOP_S = 0.891
# The speed cap's sides: the body's half-width plus at most this much.
PATH_MARGIN_M = 0.1
# The approach must look further ahead in time than the worst stop by at least
# this much: the monitor's own latency and the scans' rate, both unmeasured.
APPROACH_TIME_MARGIN_S = 0.25
# Where the local costmap publishes its (padded) footprint in Humble.
PUBLISHED_FOOTPRINT = "/local_costmap/published_footprint"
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


def _load_nav_forward_min():
    # Read the literal from the bridge's source: importing joy_trim here would
    # need the bridge's import path.
    tree = ast.parse((JOY_MAPPING.parent / "joy_trim.py").read_text(encoding="utf-8"))
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(
                getattr(t, "id", None) == "NAV_FORWARD_MIN_MPS" for t in node.targets):
            return ast.literal_eval(node.value)
    raise AssertionError("robot_bridge/joy_trim.py has no NAV_FORWARD_MIN_MPS")


NAV_FORWARD_MIN = _load_nav_forward_min()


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


def speed_cap(params):
    return params["speed_cap"]["ros__parameters"]


def cap_rectangle(params):
    """(x_min, x_max, y_min, y_max) of the speed cap's rectangle -- the old
    slow zone's, in the same flat [x1, y1, x2, y2, ...] form."""
    pts = speed_cap(params)["points"]
    assert len(pts) == 8                                   # four corners
    xs, ys = pts[0::2], pts[1::2]
    return min(xs), max(xs), min(ys), max(ys)


def cap_ratio(params):
    return speed_cap(params)["speed_limit_percent"] / 100.0


def mppi():
    return yaml.safe_load(MPPI.read_text(encoding="utf-8"))["controller_server"][
        "ros__parameters"]["FollowPath"]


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


def test_the_planners_inflation_reaches_well_past_the_body(params):
    # Past the circumscribed radius by more than the worst coast at cruise, so
    # a route keeps the graded cost between itself and a desk all the way to
    # where the robot could still stop. The planner's field only, since
    # 2026-11-25: the controller's is narrower on purpose (below), and
    # stopping in time is the collision monitor's and the speed cap's job.
    inflation = costmap(params, "global_costmap")["inflation_layer"]["inflation_radius"]
    assert 0.6 <= inflation <= 1.2
    assert inflation > CIRCUMSCRIBED + cruise(params) * WORST_STOP_S


def _inscribed(params, name):
    # The padded half-width; Humble's default footprint_padding is 0.01.
    return HALF_WIDTH + costmap(params, name).get("footprint_padding", 0.01)


def _inflated_cost(params, name, d):
    layer = costmap(params, name)["inflation_layer"]
    return 252 * math.exp(-layer["cost_scaling_factor"] * (d - _inscribed(params, name)))


# Both: the planner's, so NavFn centres the route; the controller's, so that
# hugging a desk still scores clearly worse in MPPI's CostCritic.
@pytest.mark.parametrize("name", ["local_costmap", "global_costmap"])
def test_inflation_is_steep_enough_to_centre_a_route_in_a_narrow_aisle(params, name):
    """In the office's 0.6-0.8 m aisles no cell is more than ~0.35 m from a
    desk, so only the slope near the inscribed radius can push a route to the
    middle (2026-11-12: 35 % of goal 4 within 0.3 m of a desk at 0.8 / 2.5).
    NavFn charges COST_NEUTRAL 50 + 0.8 * cost per cell: stepping 0.1 m further
    from a desk must save more than one whole cell of travel."""
    ins = _inscribed(params, name)
    saving = 0.8 * (_inflated_cost(params, name, ins + 0.05) - _inflated_cost(params, name, ins + 0.15))
    assert saving > 50


@pytest.mark.parametrize("name", ["local_costmap", "global_costmap"])
def test_inflation_radius_is_not_past_where_the_cost_is_already_zero(params, name):
    # Beyond the radius at which 252 * exp(...) rounds below 1, the layer only
    # spends CPU writing zeros.
    radius = costmap(params, name)["inflation_layer"]["inflation_radius"]
    assert _inflated_cost(params, name, radius) >= 1.0


# ---- 2026-11-25: the controller's field is narrower than the planner's -------
#
# The 11:15 Pictlab run that day (rover-jetson, edge a14690b): the real gaps
# were 1.18 m (stacked chairs) and 1.30 m (a pole), and the local costmap's
# 1.0 m / 6.0 field put cost on every cell of both, so MPPI strafed to centre
# itself (33 % of /cmd_vel sideways). The planner keeps the wide field, which
# centres its routes; the controller follows the route without fighting for
# the middle of a gap the body fits through.
PICTLAB_GAPS_M = (1.18, 1.30)


def _local_cost(params, d):
    # Zero beyond the radius: the layer writes nothing there.
    radius = costmap(params, "local_costmap")["inflation_layer"]["inflation_radius"]
    return _inflated_cost(params, "local_costmap", d) if d <= radius else 0.0


def test_the_controllers_inflation_is_no_wider_than_the_planners(params):
    local = costmap(params, "local_costmap")["inflation_layer"]
    glob = costmap(params, "global_costmap")["inflation_layer"]
    assert local["inflation_radius"] <= glob["inflation_radius"]
    # The values chosen, and the planner's untouched (NavFn still routes down
    # the middle of an aisle).
    assert (local["inflation_radius"], local["cost_scaling_factor"]) == (0.55, 10.0)
    assert (glob["inflation_radius"], glob["cost_scaling_factor"]) == (1.0, 6.0)


def test_the_controllers_inflation_still_grades_past_the_body(params):
    local = costmap(params, "local_costmap")["inflation_layer"]
    # 0.3 m of graded cost beyond the flanks at least ...
    assert local["inflation_radius"] >= _inscribed(params, "local_costmap") + 0.3
    # ... and past the padded footprint's circumscribed radius, which MPPI's
    # CostCritic uses to decide when to score the whole body rather than its
    # centre (and Nav2 warns when the inflation radius is inside it).
    pad = costmap(params, "local_costmap").get("footprint_padding", 0.01)
    assert local["inflation_radius"] > math.hypot(NOSE + pad, HALF_WIDTH + pad)


@pytest.mark.parametrize("gap", PICTLAB_GAPS_M)
def test_a_gap_the_body_fits_has_a_free_middle_for_the_controller(params, gap):
    # Centred, the robot's centre is gap/2 from each side: there the local
    # field must be zero, so MPPI has nothing to gain by strafing to the exact
    # middle. (At 1.0 / 6.0 the 1.18 m gap's middle cost ~24.)
    assert _local_cost(params, gap / 2) == 0.0
    # The planner's field still covers it: that is what centres the route.
    glob = costmap(params, "global_costmap")["inflation_layer"]
    assert glob["inflation_radius"] > gap / 2


def test_a_tenth_off_the_middle_of_the_chair_gap_is_cheap(params):
    # 0.1 m off the middle of the 1.18 m gap: ~13 now, ~43 at 1.0 / 6.0.
    assert _local_cost(params, 1.18 / 2 - 0.1) < 20


def test_rpp_reads_obstacle_distance_with_the_local_costmaps_decay(params):
    # RPP turns a cell's cost back into a distance with this factor; if it does
    # not match the inflation layer's, its cost-regulated slowdown is computed
    # at the wrong distance. It reads the LOCAL costmap, whose factor is no
    # longer the global one's (2026-11-25).
    local = costmap(params, "local_costmap")["inflation_layer"]
    assert rpp(params)["inflation_cost_scaling_factor"] == local["cost_scaling_factor"] == 10.0


# ---- the planner ----------------------------------------------------------------

def planner(params):
    return params["planner_server"]["ros__parameters"]["GridBased"]


def test_the_planner_is_navfn_under_the_id_the_trees_ask_for(params):
    """Not Smac 2D (2026-11-12): offline it centred routes no better than NavFn
    with steep inflation, and it refuses a start inside the inscribed radius --
    where this robot stands after a stop in a narrow aisle. NavFn clears the
    robot's own cell. The behaviour trees ask for planner_id GridBased."""
    assert params["planner_server"]["ros__parameters"]["planner_plugins"] == ["GridBased"]
    assert planner(params)["plugin"] == "nav2_navfn_planner/NavfnPlanner"
    assert planner(params)["allow_unknown"] is False


def test_a_moved_goal_stays_inside_what_the_goal_checker_accepts(params):
    # The planner may end the path up to `tolerance` from a blocked goal; the
    # goal checker must then still call that arrival a success.
    checker = params["controller_server"]["ros__parameters"]["general_goal_checker"]
    assert 0.0 < planner(params)["tolerance"] <= checker["xy_goal_tolerance"]


# ---- the collision monitor's approach, and the speed cap in the body's path ---------

def approach(params):
    return monitor(params)["footprint_approach"]


def test_the_monitor_approaches_with_the_body_and_never_stops(params):
    # No stop shape at all. A stop zeroes rotation too in Humble: the stop
    # rectangle froze the robot beside desk corners (2026-11-12), and the
    # touch box at the nose froze it nose-to-a-pillar after a turn, waiting
    # for an operator (Pictlab, 2026-11-23). The approach projects turns too
    # and does not slow one that clears.
    # Nor a slowdown since 2026-11-24: the slow zone is the speed cap now.
    cm = monitor(params)
    assert cm["polygons"] == ["footprint_approach"]
    assert cm["footprint_approach"]["action_type"] == "approach"
    assert "stop_zone" not in cm and "touch_zone" not in cm and "slow_zone" not in cm
    stops = [k for k, v in cm.items() if isinstance(v, dict) and v.get("action_type") == "stop"]
    assert stops == []


def test_the_approach_stops_stepping_further_out_than_the_robot_coasts(params):
    # What the touch box was for: the approach asks for gap / T, and the
    # bridge once lifted every small ask to the 0.07 m/s floor, so the robot
    # crept into what was ahead. The bridge now drops a Nav2 ask under
    # NAV_FORWARD_MIN_MPS, so stepping ends with gap = min x T -- which must
    # be more than the worst coast from the floor speed.
    gap_when_stepping_ends = NAV_FORWARD_MIN * approach(params)["time_before_collision"]
    assert gap_when_stepping_ends > FORWARD_FLOOR * WORST_STOP_S
    # And it only drops asks the floor would have lifted.
    assert 0.0 < NAV_FORWARD_MIN < FORWARD_FLOOR


def test_the_approach_shape_is_the_local_costmaps_published_footprint(params):
    zone = approach(params)
    assert zone["type"] == "polygon"
    assert zone["footprint_topic"] == PUBLISHED_FOOTPRINT
    # Humble takes the footprint topic only when `points` is NOT set; with
    # points it would project that fixed shape instead of the body.
    assert "points" not in zone


def test_the_approach_looks_further_ahead_than_the_worst_stop(params):
    assert approach(params)["time_before_collision"] >= WORST_STOP_S + APPROACH_TIME_MARGIN_S


def test_the_approach_at_cruise_reaches_past_the_worst_coast(params):
    # Ahead of the nose, the projection at cruise must cover at least the coast
    # after the last command, with the same margin the stop zone had to keep.
    reach = cruise(params) * approach(params)["time_before_collision"]
    assert reach >= cruise(params) * WORST_STOP_S + MIN_FRONT_MARGIN


def test_the_approach_projection_never_steps_over_a_costmap_cell(params):
    # Each simulation step at cruise moves the body less than one cell, so a
    # thin obstacle (a chair leg) cannot fall between two projected poses.
    step = approach(params)["simulation_time_step"]
    assert 0.0 < step <= 0.1
    assert cruise(params) * step <= costmap(params, "local_costmap")["resolution"]


def test_the_cap_rectangle_contains_the_body(params):
    x0, x1, y0, y1 = cap_rectangle(params)
    assert x0 <= -NOSE and x1 >= NOSE
    assert y0 <= -HALF_WIDTH and y1 >= HALF_WIDTH


def test_the_cap_rectangle_covers_the_tail_with_a_margin(params):
    # Nav2 never reverses here, but a turn in place sweeps the tail.
    rear, _, _, _ = cap_rectangle(params)
    assert rear <= -NOSE - MIN_FRONT_MARGIN


def test_the_cap_leaves_a_whole_stopping_distance_before_the_approach_acts(params):
    # The robot is told to slow by the time the approach's reach at cruise
    # (nose + cruise * time_before_collision) meets an obstacle. As the slow
    # zone this held exactly; as a cap it reaches the robot ~0.13 m later
    # (MPPI's next cycle, then the smoother's deceleration -- nav2_quad.yaml
    # speed_cap), which this margin does NOT cover: an open question, not a
    # safety one (the approach looks 1.2 s ahead at any speed).
    _, front, _, _ = cap_rectangle(params)
    approach_reach = NOSE + cruise(params) * approach(params)["time_before_collision"]
    assert front >= approach_reach + cruise(params) * WORST_STOP_S + MIN_FRONT_MARGIN


def test_the_cap_rectangle_is_the_bodys_path_not_the_corridor(params):
    # Wide enough to hold the body, narrow enough that a corridor's walls do
    # not sway in and out of it: at +-0.45 they did, and the speed after the
    # monitor flipped 0.15 <-> 0.4 m/s along Pictlab's corridors (2026-11-24).
    _, _, y0, y1 = cap_rectangle(params)
    for half in (-y0, y1):
        assert HALF_WIDTH < half <= HALF_WIDTH + PATH_MARGIN_M


def test_the_capped_cruise_is_above_the_forward_floor(params):
    # joy_mapping lifts any smaller forward request to its floor, so a cap
    # below it would be a lie. Under the cap the controller plans up to
    # ratio x its top speed: MPPI's vx_max, RPP's desired_linear_vel.
    for top in (mppi()["vx_max"], cruise(params)):
        assert cap_ratio(params) * top >= FORWARD_FLOOR
    # And the capped cruise is the one whose coast the front was sized for.
    assert cap_ratio(params) * cruise(params) * WORST_STOP_S <= 0.2


def test_the_capped_turn_is_above_the_turn_floor(params):
    # Humble MPPI's setSpeedLimit scales wz_max by the same ratio as vx_max
    # (libmppi_controller.so 1.1.20, read on rover-jetson 2026-11-24).
    assert cap_ratio(params) * mppi()["wz_max"] >= TURN_FLOOR


def test_the_approach_is_drawn_and_spells_its_trigger_for_humble_and_later(params):
    # Humble: max_points (act on MORE than this many); later: min_points (AT
    # LEAST this many). Same threshold, both spellings.
    zone = approach(params)
    assert zone["max_points"] + 1 == zone["min_points"]
    assert zone["visualize"] is True
    assert zone["polygon_pub_topic"]


def test_the_zones_are_fed_by_the_restamped_robot_scans(params):
    cm = monitor(params)
    assert cm["observation_sources"] == ["front", "back"]
    assert {cm["front"]["topic"], cm["back"]["topic"]} == {"/front_scan_now", "/back_scan_now"}


# Dobot's spec for the point-leg robot: 761 x 372 mm standing.
SPEC_LENGTH = 0.761
SPEC_WIDTH = 0.372


def test_the_footprint_is_dobots_spec_for_the_standing_robot():
    """0.65 x 0.35 left 5.5 cm of nose and tail outside the footprint
    (2026-11-12). The constants above are the spec to the centimetre."""
    assert BODY_LENGTH == pytest.approx(SPEC_LENGTH, abs=0.005)
    assert BODY_WIDTH == pytest.approx(SPEC_WIDTH, abs=0.005)
