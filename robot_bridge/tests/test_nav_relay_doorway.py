"""Door prompts, relay side (0.0.43): the static route (route_options with
`static`: the planning grid alone, no live obstacles) and the `doorway`
question (is there a way through the door polygon with clearance over
inflate_m, from the local costmap's lethal cells) on synthetic grids."""
import json
import pathlib

import numpy as np

import nav_relay_process as relay
import route_options
from nav_relay_process import parse_command_line
from route_options import doorway_state

RES = 0.05
SOURCE = pathlib.Path(relay.__file__).read_text(encoding="utf-8")

# A wall across x = 5 with a 1.0 m doorway at y 1.0..2.0; the door polygon
# covers the frame and 0.3 m either side.
DOOR = [(4.6, 0.9), (5.4, 0.9), (5.4, 2.1), (4.6, 2.1)]
ROBOT = (3.6, 1.5)


def _box(x0, x1, y0, y1):
    xs = np.arange(x0 + RES / 2, x1, RES)
    ys = np.arange(y0 + RES / 2, y1, RES)
    gx, gy = np.meshgrid(xs, ys)
    return np.column_stack([gx.ravel(), gy.ravel()])


def _walls():
    """The wall either side of the doorway, as the local costmap's lethal cells."""
    return np.vstack([_box(4.9, 5.1, -1.0, 1.0), _box(4.9, 5.1, 2.0, 4.0)])


def _live(points, age_s=0.3):
    return route_options.LiveObstacles(np.asarray(points, dtype=float).reshape(-1, 2), age_s)


# --- doorway_state ------------------------------------------------------------------------------


def test_an_open_doorway_is_clear():
    state, why = doorway_state(_live(_walls()), DOOR, ROBOT)
    assert state == "clear", why


def test_a_shut_door_is_blocked():
    leaf = _box(4.9, 5.1, 1.0, 2.0)
    state, why = doorway_state(_live(np.vstack([_walls(), leaf])), DOOR, ROBOT)
    assert state == "blocked" and why


def test_a_door_ajar_too_narrow_for_the_robot_is_blocked():
    # 0.35 m left: under 2 x 0.21 m
    leaf = _box(4.9, 5.1, 1.0, 1.65)
    assert doorway_state(_live(np.vstack([_walls(), leaf])), DOOR, ROBOT)[0] == "blocked"


def test_a_door_ajar_wide_enough_is_clear():
    leaf = _box(4.9, 5.1, 1.0, 1.3)                       # 0.7 m left
    assert doorway_state(_live(np.vstack([_walls(), leaf])), DOOR, ROBOT)[0] == "clear"


def test_from_the_far_side_too():
    leaf = _box(4.9, 5.1, 1.0, 2.0)
    assert doorway_state(_live(np.vstack([_walls(), leaf])), DOOR, (6.4, 1.5))[0] == "blocked"
    assert doorway_state(_live(_walls()), DOOR, (6.4, 1.5))[0] == "clear"


def test_no_local_costmap_is_unknown():
    state, why = doorway_state(None, DOOR, ROBOT, no_live_reason="local costmap 2.0 s old")
    assert state == "unknown" and "2.0 s old" in why


def test_a_door_outside_the_local_costmap_is_unknown():
    far = [(x + 6.0, y) for x, y in DOOR]
    assert doorway_state(_live(_walls()), far, ROBOT)[0] == "unknown"


# --- the static route -----------------------------------------------------------------------------


def _grid_with_doorway():
    cells = np.zeros((int(4 / RES), int(10 / RES)), dtype=np.int16)
    cells[0, :] = cells[-1, :] = cells[:, 0] = cells[:, -1] = 100
    col = int(5.0 / RES)
    cells[:, col - 2:col + 2] = 100
    cells[int(1.0 / RES):int(2.0 / RES), col - 2:col + 2] = 0
    return route_options.PlanGrid.from_occupancy(cells.ravel().tolist(), cells.shape[1], cells.shape[0], RES, (0, 0))


def _options_line(**over):
    body = {"id": 9, "robot": [2, 1.5], "goal": [8, 1.5], "start": None, "stuck_at": None,
            "block_m": 0.0, "inflate_m": 0.21, "budget_s": 1.5}
    body.update(over)
    return json.dumps({"route_options": body})


def test_static_parses_and_defaults_off():
    assert parse_command_line(_options_line(static=True))["route_options"]["static"] is True
    assert "static" not in parse_command_line(_options_line())["route_options"]
    assert isinstance(parse_command_line(_options_line(static="yes")), str)


def test_a_static_route_ignores_live_obstacles():
    request = parse_command_line(_options_line(static=True))["route_options"]
    shut = _live(np.vstack([_walls(), _box(4.9, 5.1, 1.0, 2.0)]))
    answer = relay.route_options_job(request, _grid_with_doorway(), shut)["route_options_result"]
    assert answer["obstacle_source"] == "none"
    a = answer["routes"][0]
    assert a["id"] == "A" and a["length_m"] < 6.5               # straight through the doorway
    # the same request without `static` sees the shut door
    live = relay.route_options_job(parse_command_line(_options_line())["route_options"], _grid_with_doorway(),
                                   shut)["route_options_result"]
    assert live["routes"] == []


# --- the doorway line -----------------------------------------------------------------------------


def _doorway_line(**over):
    body = {"id": 5, "polygon": [list(p) for p in DOOR], "robot": list(ROBOT), "inflate_m": 0.21}
    body.update(over)
    return json.dumps({"doorway": body})


def test_doorway_parses():
    parsed = parse_command_line(_doorway_line())
    assert parsed == {"doorway": {"id": 5, "polygon": [tuple(map(float, p)) for p in DOOR],
                                  "robot": (3.6, 1.5), "inflate_m": 0.21}}


def test_doorway_refusals():
    for over in ({"id": None}, {"polygon": [[0, 0], [1, 0]]}, {"polygon": "door"}, {"robot": [1]},
                 {"inflate_m": 3.0}, {"polygon": [[0, 0], [1, 0], [1, float("nan")]]}):
        assert isinstance(parse_command_line(_doorway_line(**over)), str), over


def test_doorway_job_answers():
    request = parse_command_line(_doorway_line())["doorway"]
    shut = _live(np.vstack([_walls(), _box(4.9, 5.1, 1.0, 2.0)]))
    blocked = relay.doorway_job(request, shut, None)["doorway_result"]
    assert (blocked["id"], blocked["state"]) == (5, "blocked") and isinstance(blocked["reason"], str)
    assert relay.doorway_job(request, _live(_walls()), None)["doorway_result"]["state"] == "clear"
    unknown = relay.doorway_job(request, None, "no local costmap")["doorway_result"]
    assert unknown == {"id": 5, "state": "unknown", "reason": "no local costmap"}


def test_the_ros_half_answers_doorway_on_its_own_thread():
    assert 'elif "doorway" in command:' in SOURCE
    assert "def run_doorway(request: dict)" in SOURCE
