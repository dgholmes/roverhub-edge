"""When a walk gets stuck, relay side (nav_relay_process.py WHEN A WALK GETS
STUCK): the new lines' parsing, the route densified for FollowPath, the planned
path a chosen route publishes, the costmap clear and the options answer. The
ROS half needs Nav2; what can be is pinned in the source."""
import math
import pathlib

import numpy as np

import nav_relay_process as relay
from nav_relay_process import PathFeed, parse_command_line, route_poses

SOURCE = pathlib.Path(relay.__file__).read_text(encoding="utf-8")


# --- parsing ------------------------------------------------------------------------


def test_follow_parses():
    line = '{"follow": {"id": 7, "points": [[0, 0], [1.5, 0.25]], "yaw": null}}'
    assert parse_command_line(line) == {"follow": {"id": 7, "points": [(0.0, 0.0), (1.5, 0.25)], "yaw": None}}
    assert parse_command_line('{"follow": {"id": 1, "points": [[0, 0], [1, 0]], "yaw": 1.0}}')["follow"]["yaw"] == 1.0


def test_follow_refusals():
    for bad in ('{"follow": {"id": 1, "points": [[0, 0]]}}',
                '{"follow": {"id": 1, "points": [[0, 0], [1, NaN]]}}',
                '{"follow": {"id": 1, "points": [[0, 0], [1, true]]}}',
                '{"follow": {"id": 1, "points": [[0, 0], [1, 0, 2]]}}',
                '{"follow": {"id": -1, "points": [[0, 0], [1, 0]]}}',
                '{"follow": {"id": 1, "points": [[0, 0], [1, 0]], "yaw": "north"}}',
                '{"follow": [[0, 0], [1, 0]]}'):
        assert isinstance(parse_command_line(bad), str), bad
    too_many = [[i * 0.01, 0] for i in range(relay.FOLLOW_MAX_POINTS + 1)]
    import json
    assert isinstance(parse_command_line(json.dumps({"follow": {"id": 1, "points": too_many}})), str)


def test_clear_costmaps_parses():
    assert parse_command_line('{"clear_costmaps": {"id": 3}}') == {"clear_costmaps": {"id": 3}}
    assert isinstance(parse_command_line('{"clear_costmaps": {}}'), str)
    assert isinstance(parse_command_line('{"clear_costmaps": true}'), str)


def _options_line(**over):
    body = {"id": 4, "robot": [1, 2], "goal": [5, 2], "start": None, "stuck_at": [2, 2],
            "block_m": 0.6, "inflate_m": 0.21, "budget_s": 1.5}
    body.update(over)
    import json
    return json.dumps({"route_options": body})


def test_route_options_parses():
    parsed = parse_command_line(_options_line())
    assert parsed == {"route_options": {"id": 4, "robot": (1.0, 2.0), "goal": (5.0, 2.0), "start": None,
                                        "stuck_at": (2.0, 2.0), "block_m": 0.6, "inflate_m": 0.21,
                                        "budget_s": 1.5}}
    assert parse_command_line(_options_line(start=[0, 0]))["route_options"]["start"] == (0.0, 0.0)


def test_route_options_refusals():
    for over in ({"id": None}, {"robot": None}, {"goal": [1]}, {"stuck_at": "x"}, {"block_m": -1},
                 {"inflate_m": 2.0}, {"budget_s": 0}, {"budget_s": 60}):
        assert isinstance(parse_command_line(_options_line(**over)), str), over


def test_the_refusal_names_every_line():
    why = parse_command_line('{"goal": {"x": 1, "y": 1}, "cancel": true}')
    for key in ("follow", "clear_costmaps", "route_options"):
        assert key in why


# --- the route as FollowPath gets it ---------------------------------------------------


def test_route_poses_are_dense_face_along_and_keep_the_corners():
    poses = route_poses([(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)], None)
    assert poses[0] == (0.0, 0.0, 0.0)
    assert poses[-1][:2] == (1.0, 1.0) and math.isclose(poses[-1][2], math.pi / 2)
    assert (1.0, 0.0) in [p[:2] for p in poses]
    gaps = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(poses, poses[1:], strict=False)]
    assert max(gaps) <= relay.FOLLOW_STEP_M + 1e-9
    assert all(p[2] == 0.0 for p in poses if p[1] == 0.0 and p[0] < 1.0)


def test_route_poses_end_facing_the_goal_yaw_and_skip_repeats():
    poses = route_poses([(0.0, 0.0), (0.0, 0.0), (0.2, 0.0)], 1.25)
    assert poses[-1] == (0.2, 0.0, 1.25)
    assert len(poses) == 5  # 0, .05, .1, .15 and the end
    assert route_poses([(2.0, 3.0)], None) == [(2.0, 3.0, 0.0)]


# --- the planned path of a chosen route --------------------------------------------------


def test_a_chosen_route_is_the_goals_path_at_once_and_kept_alive():
    feed = PathFeed()
    feed.begin(9, 100.0)
    feed.set_route([(0.0, 0.0), (2.0, 0.0)], 2.0)
    due = feed.due(1.0)
    assert due is not None and due[1] is None
    line = feed.line(due[0], None, 123.0, 1.0)
    assert line == {"nav_path": {"t": 123.0, "points": [[0.0, 0.0], [2.0, 0.0]], "length_m": 2.0,
                                 "failed": False, "goal": 9}}
    assert feed.due(1.2) is None
    again = feed.due(1.0 + relay.NAV_PATH_KEEPALIVE_S)
    assert again is not None and feed.line(again[0], None, 124.0, 3.5)["nav_path"]["points"]


def test_set_route_before_begin_does_nothing():
    feed = PathFeed()
    feed.set_route([(0.0, 0.0), (1.0, 0.0)], 1.0)
    assert feed.due(5.0) is None


# --- clearing the costmaps ----------------------------------------------------------------


def test_clear_costmaps_clears_both_and_reports_each_failure():
    called = []
    assert relay.clear_costmaps_job({"id": 2}, lambda s: called.append(s)) == {
        "clear_costmaps_result": {"id": 2, "ok": True, "reason": None}}
    assert called == list(relay.CLEAR_COSTMAP_SERVICES)

    def flaky(service):
        if "local" in service:
            raise RuntimeError("boom")
        return "not available within 2s"

    answer = relay.clear_costmaps_job({"id": 3}, flaky)["clear_costmaps_result"]
    assert answer["ok"] is False
    assert "global_costmap" in answer["reason"] and "boom" in answer["reason"]


# --- the options answer ----------------------------------------------------------------------


def test_route_options_job_answers_with_the_options():
    import route_options

    res = 0.05
    cells = np.zeros((int(6 / res), int(10 / res)), dtype=np.int16)
    cells[0, :] = cells[-1, :] = cells[:, 0] = cells[:, -1] = 100
    grid = route_options.PlanGrid.from_occupancy(cells.ravel().tolist(), cells.shape[1], cells.shape[0], res, (0, 0))
    request = parse_command_line(_options_line(robot=[2, 3], goal=[8, 3], stuck_at=[5, 3], start=[1, 1]))
    answer = relay.route_options_job(request["route_options"], grid)["route_options_result"]
    assert answer["id"] == 4
    assert [r["id"] for r in answer["routes"]] == ["A", "B"]
    assert answer["back"]["id"] == "back" and answer["nearest"] is None
    assert answer["routes"][0]["points"][0] == [2.0, 3.0]
    assert isinstance(answer["ms"], int)


def test_route_options_job_without_a_map():
    request = parse_command_line(_options_line())["route_options"]
    answer = relay.route_options_job(request, None)["route_options_result"]
    assert answer["reason"] == "no_map" and answer["routes"] == []


def test_route_options_job_with_the_local_costmap_reads_the_obstacle():
    # A corridor 1.2 m wide (y 1.0..2.2) with a 0.3 m box on its floor side: the
    # disc would close it, the costmap's box leaves 0.9 m (THE LOCAL COSTMAP).
    import route_options

    res = 0.05
    cells = np.full((int(3.2 / res), int(10 / res)), 100, dtype=np.int16)
    cells[int(1.0 / res):int(2.2 / res), 1:-1] = 0
    grid = route_options.PlanGrid.from_occupancy(cells.ravel().tolist(), cells.shape[1], cells.shape[0], res, (0, 0))
    costmap = np.zeros((40, 40), dtype=np.int16)       # odom == map here; origin (3.5, 0.5)
    costmap[10:16, 26:34] = 100                         # x 4.8..5.2, y 1.0..1.3
    costmap[16:18, 26:34] = 99                          # its inscribed ring: not the obstacle
    live = route_options.LiveObstacles.from_costmap(costmap.ravel().tolist(), 40, 40, res, (3.5, 0.5, 0.0), [],
                                                    (0.0, 0.0, 0.0), 0.4)
    request = parse_command_line(_options_line(robot=[4, 1.6], goal=[8, 1.6], stuck_at=[4.7, 1.6]))["route_options"]
    answer = relay.route_options_job(request, grid, live)["route_options_result"]
    assert answer["obstacle_source"] == "live"
    assert [r["id"] for r in answer["routes"]] == ["A"]
    opening = answer["opening"]
    assert opening["fits"] is True and opening["through"] is True and abs(opening["width_m"] - 0.9) <= 0.1
    assert answer["notes"][0].startswith("obstacles live: through the opening (0.9")
    # without it: the disc, and why
    guessed = relay.route_options_job(request, grid, None, "local costmap 2.0 s old")["route_options_result"]
    assert guessed["obstacle_source"] == "guessed" and guessed["routes"] == []
    assert guessed["notes"][0] == "obstacles guessed (local costmap 2.0 s old): a 0.6 m disc round the stuck spot"


def test_local_costmap_age():
    assert relay.local_costmap_age(None, 10.0) == (None, "no local costmap")
    assert relay.local_costmap_age(9.0, 10.0) == (1.0, None)
    age, why = relay.local_costmap_age(7.5, 10.0)
    assert age == 2.5 and why == "local costmap 2.5 s old"
    assert relay.LOCAL_COSTMAP_MAX_AGE_S == 1.5


# --- pinned in the ROS half ------------------------------------------------------------------


def test_the_ros_half_walks_with_follow_path_on_the_controller():
    assert "from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose" in SOURCE
    assert "ActionClient(node, FollowPath, FOLLOW_ACTION)" in SOURCE
    assert relay.FOLLOW_ACTION == "follow_path"
    assert relay.FOLLOW_CONTROLLER_ID == "FollowPath"
    assert relay.FOLLOW_GOAL_CHECKER_ID == "general_goal_checker"
    # the same tracker and goal_state words as a NavigateToPose goal
    assert "follow_client.send_goal_async(request).add_done_callback(lambda f: on_goal_response(token, gid, f))" in SOURCE


def test_the_ids_match_the_controller_config():
    yaml_text = (pathlib.Path(relay.__file__).resolve().parents[1] / "nav_stack" / "config"
                 / "nav2_quad.yaml").read_text(encoding="utf-8")
    assert "controller_plugins: [FollowPath]" in yaml_text
    assert "goal_checker_plugins: [general_goal_checker]" in yaml_text


def test_the_ros_half_reads_the_served_planning_grid_and_clears_both_costmaps():
    assert relay.PLANNING_MAP_TOPIC == "/planning_map"
    assert "node.create_subscription(OccupancyGrid, PLANNING_MAP_TOPIC, on_planning_map, map_qos" in SOURCE
    assert relay.CLEAR_COSTMAP_SERVICES == ("/global_costmap/clear_entirely_global_costmap",
                                            "/local_costmap/clear_entirely_local_costmap")
    assert "node.create_client(ClearEntireCostmap, service" in SOURCE


def test_the_ros_half_keeps_the_local_costmap_raw_and_decodes_it_only_when_asked():
    assert relay.LOCAL_COSTMAP_TOPIC == "/local_costmap/costmap"
    assert relay.LOCAL_COSTMAP_UPDATES_TOPIC == "/local_costmap/costmap_updates"
    assert "node.create_subscription(OccupancyGrid, LOCAL_COSTMAP_TOPIC, on_local_costmap, map_qos," in SOURCE
    assert SOURCE.count("callback_group=local_costmap_group, raw=True)") == 2
    assert "OccupancyGridUpdate, LOCAL_COSTMAP_UPDATES_TOPIC, on_local_costmap_update," in SOURCE
    # a full grid starts the updates over; only the last few are kept
    assert 'state["local_costmap_updates"] = []' in SOURCE
    assert "if len(updates) > LOCAL_COSTMAP_UPDATES_KEEP:" in SOURCE
    # into the map frame with the latest map -> <costmap frame>
    assert "to_map = latest_pose(MAP_FRAME, frame)" in SOURCE
    assert "_emit(route_options_job(request, plan_grid(), live, no_live))" in SOURCE


# --- stairs obstacles (stairs_nav2.py, 2026-12-11) ---------------------------------------------


def test_stairs_obstacles_parses():
    assert parse_command_line('{"stairs_obstacles": {"id": 4, "on": false}}') == {
        "stairs_obstacles": {"id": 4, "on": False}}
    for bad in ('{"stairs_obstacles": {"id": 4}}', '{"stairs_obstacles": {"on": true}}',
                '{"stairs_obstacles": {"id": 4, "on": 0}}', '{"stairs_obstacles": true}'):
        assert isinstance(parse_command_line(bad), str), bad


def test_stairs_obstacles_off_bypasses_the_monitor_first_and_sets_every_live_layer():
    calls = []
    answer = relay.stairs_obstacles_job(
        {"id": 5, "on": False},
        lambda node, name, value: calls.append(("param", node, name, value)) or (
            "absent" if name.startswith("scan_") else None),
        lambda flag: calls.append(("bypass", flag)))
    assert calls[0] == ("bypass", True)
    assert [(c[1], c[2], c[3]) for c in calls[1:]] == [(n, p, False) for n, p in relay.STAIRS_OBSTACLE_PARAMS]
    body = answer["stairs_obstacles_result"]
    assert body["ok"] is True and body["on"] is False
    assert body["absent"] == ["/global_costmap/global_costmap:scan_obstacle_layer.enabled"]


def test_stairs_obstacles_on_tries_every_layer_and_lifts_the_bypass_last_even_on_failure():
    calls = []

    def set_param(node, name, value):
        calls.append(("param", name, value))
        if "local" in node:
            raise RuntimeError("boom")
        return None
    body = relay.stairs_obstacles_job({"id": 6, "on": True}, set_param,
                                      lambda flag: calls.append(("bypass", flag)))["stairs_obstacles_result"]
    assert calls[-1] == ("bypass", False) and len(calls) == 1 + len(relay.STAIRS_OBSTACLE_PARAMS)
    assert body["ok"] is False and "boom" in body["reason"]


def test_the_layers_named_are_the_live_layers_in_the_nav_stack_config():
    root = pathlib.Path(relay.__file__).resolve().parent.parent / "nav_stack" / "config"
    text = (root / "nav2_quad.yaml").read_text(encoding="utf-8") + (root / "obstacle_cloud.yaml").read_text(
        encoding="utf-8")
    for _node, param in relay.STAIRS_OBSTACLE_PARAMS:
        assert f"{param.split('.')[0]}:" in text, param
    # The relay switches the velocity source while bypassed, and restores at start.
    assert '"/cmd_vel_smoothed", on_cmd_vel_smoothed' in SOURCE
    assert "restore_stairs_obstacles" in SOURCE
