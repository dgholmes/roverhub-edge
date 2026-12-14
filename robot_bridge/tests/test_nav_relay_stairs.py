"""STAIRS DETECTION, relay side (2026-12-12): the detect_stairs line, the
lidar mount from the environment, the accelerometer average, and
StairSession on synthetic lidar frames (the ROS half needs a robot)."""
import json
import math
import pathlib

import numpy as np
import pytest

import nav_relay_process as relay
import stair_detector as sd
from nav_relay_process import StairSession, parse_command_line, stair_accel_g, stair_mount_config
from stair_synth import Flight, body_scan, down_flight_surfaces, flight_surfaces, floor_around

SOURCE = pathlib.Path(relay.__file__).read_text(encoding="utf-8")
CFG = stair_mount_config({})
LIDAR_AT = (CFG["x"], CFG["y"], CFG["height"])
MOUNT = sd.SensorMount(x=CFG["x"], y=CFG["y"], roll=math.radians(CFG["roll_deg"]),
                       pitch=math.radians(CFG["pitch_deg"]))


def _line(**over):
    body = {"id": 7, "direction": "up", "timeout_s": 4.0, "floor_z_m": 1.97, "prior": None}
    body.update(over)
    return parse_command_line(json.dumps({"detect_stairs": body}))


# --- the line -------------------------------------------------------------------------------------


def test_a_detect_stairs_line_parses():
    prior = {"edge_mid_map": [1.0, 2.0], "heading_map_rad": 0.5, "riser_m": 0.164, "width_m": 1.2, "steps": 12}
    got = _line(prior=prior)
    assert got == {"detect_stairs": {"id": 7, "direction": "up", "timeout_s": 4.0, "floor_z_m": 1.97,
                                     "prior": {"edge_mid_map": (1.0, 2.0), "heading_map_rad": 0.5,
                                               "riser_m": 0.164, "tread_m": None, "width_m": 1.2,
                                               "steps": 12}}}
    assert _line(prior=dict(prior, tread_m=0.29))["detect_stairs"]["prior"]["tread_m"] == 0.29
    bare = _line(prior={"edge_mid_map": [1, 2], "heading_map_rad": 0, "riser_m": None, "width_m": None,
                        "steps": None})
    assert bare["detect_stairs"]["prior"]["riser_m"] is None
    assert _line(floor_z_m=None)["detect_stairs"]["floor_z_m"] is None


@pytest.mark.parametrize("over,why", [
    ({"direction": "sideways"}, "direction"),
    ({"timeout_s": 0}, "timeout_s"),
    ({"timeout_s": 31}, "timeout_s"),
    ({"timeout_s": "4"}, "timeout_s"),
    ({"floor_z_m": "1"}, "floor_z_m"),
    ({"prior": [1, 2]}, "prior"),
    ({"prior": {"edge_mid_map": [1], "heading_map_rad": 0}}, "edge_mid_map"),
    ({"prior": {"edge_mid_map": [1, 2], "heading_map_rad": None}}, "heading_map_rad"),
    ({"prior": {"edge_mid_map": [1, 2], "heading_map_rad": 0, "riser_m": 0.9}}, "riser_m"),
    ({"prior": {"edge_mid_map": [1, 2], "heading_map_rad": 0, "steps": 2.5}}, "steps"),
])
def test_a_bad_detect_stairs_line_is_refused(over, why):
    got = _line(**over)
    assert isinstance(got, str) and why in got


def test_no_id_is_refused_and_the_one_per_line_message_names_it():
    assert parse_command_line(json.dumps({"detect_stairs": {"direction": "up", "timeout_s": 1}})) == \
        "detect_stairs needs an id"
    assert "detect_stairs" in parse_command_line(json.dumps({"detect_stairs": {}, "cancel": True}))


def test_it_runs_on_its_own_thread_and_only_when_asked():
    assert 'elif "detect_stairs" in command:' in SOURCE
    assert "def run_detect_stairs(request: dict)" in SOURCE
    assert "target=run_detect_stairs" in SOURCE
    # subscribed on the first request, not at start
    assert "stair_subscribe()" in SOURCE.split("def run_detect_stairs")[1]


# --- the mount and the accelerometer ---------------------------------------------------------------


def test_robot_cameras_are_read_only_while_a_request_runs():
    """2026-12-13: the robot's depth camera is subscribed per request (after
    the lidar, only when NAV_CAMERA_SOURCES names robot and no
    STAIR_DEPTH_TOPIC is set) and dropped when the request ends; a camera
    that sends nothing leaves the lidar-only loop as it was."""
    body = SOURCE.split("def run_detect_stairs")[1].split("clear_group =")[0]
    assert "if stair_cams and not stair_cfg[\"depth_topic\"]:" in body
    assert body.index("stair_subscribe()") < body.index("stair_cam_subscribe(cam)")
    assert "stair_cam_unsubscribe()" in body.split("finally:")[1]
    assert "node.destroy_subscription(sub)" in SOURCE
    # the lidar still clocks the frames while it publishes; the camera alone only without it
    assert "elif not lidar_fresh and cam_fresh:" in body


def test_the_mount_comes_from_the_environment():
    assert CFG == {"x": 0.234, "y": 0.015, "height": 0.567, "pitch_deg": 20.49, "roll_deg": -1.59,
                   "depth_topic": None}
    got = stair_mount_config({"STAIR_LIDAR_HEIGHT_M": "0.61", "STAIR_LIDAR_PITCH_DEG": "25",
                              "STAIR_LIDAR_ROLL_DEG": "nonsense", "STAIR_DEPTH_TOPIC": " /cam/points "})
    assert got["height"] == 0.61 and got["pitch_deg"] == 25.0
    assert got["roll_deg"] == -1.59          # unreadable: the default, not a crash
    assert got["depth_topic"] == "/cam/points"


def test_the_accelerometer_average_in_g_whatever_the_driver_reports():
    still = [(0.34, 0.0, 0.94)] * 50
    assert stair_accel_g(still) == pytest.approx([0.34, 0.0, 0.94])
    assert stair_accel_g([(a * 9.80665, b * 9.80665, c * 9.80665) for a, b, c in still]) == \
        pytest.approx([0.34, 0.0, 0.94])
    assert stair_accel_g([]) is None
    accelerating = [(0.34, 0.0, 1.4)] * 50     # 1.46 g: the body is not still
    assert stair_accel_g(accelerating) is None


# --- StairSession on synthetic frames ---------------------------------------------------------------


def _lidar_frame(*clouds, seed=0):
    """A scan by the backpack lidar (floor at z = 0) in the LIDAR's own frame."""
    body = body_scan(*clouds, sensor_xyz=LIDAR_AT, sensor_pitch_deg=CFG["pitch_deg"], seed=seed)
    rel = body - np.array([MOUNT.x, MOUNT.y, CFG["height"]])
    return rel @ MOUNT.rotation()             # R^T p, row-wise


def _accel_level():
    """What the lidar's accelerometer reads on a level body, in g."""
    return list(MOUNT.rotation().T @ np.array([0.0, 0.0, 1.0]))


def _request(direction="up", prior=None, timeout_s=5.0):
    return {"id": 3, "direction": direction, "timeout_s": timeout_s, "floor_z_m": 0.0, "prior": prior}


POSE = (3.0, 1.0, 0.5)    # the robot in the map


def _map_xy(xy, pose=POSE):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0] + c * xy[0] - s * xy[1], pose[1] + s * xy[0] + c * xy[1])


def _up_scene():
    f = Flight(start_xy=(2.0, 0.0), heading=0.0)
    return flight_surfaces(f), floor_around(f)


def test_an_up_flight_is_confirmed_after_three_frames_in_the_map_frame():
    session = StairSession(_request(), CFG, now=0.0)
    for k in range(3):
        assert not session.done(0.5 * k)
        session.add(_lidar_frame(*_up_scene(), seed=k), _accel_level(), POSE, captured_at=0.5 * k)
    assert session.done(1.0)
    det, reason = session.answer(now=1.2)
    assert reason is None and det["confirmed"] and det["direction"] == "up"
    ex, ey = _map_xy((2.0, 0.0))
    assert det["edge_mid_map"] == pytest.approx([ex, ey], abs=0.06)
    assert det["heading_map_rad"] == pytest.approx(0.5, abs=math.radians(2.5))
    assert det["riser_m"] == pytest.approx(0.164, abs=0.01)
    assert det["tread_m"] == pytest.approx(0.30, abs=0.02)
    assert det["steps_seen"] >= 3 and det["source"] == "lidar" and det["prior_offset"] is None
    assert det["age_s"] == pytest.approx(0.2)
    line = session.result_line(1.2)["detect_stairs_result"]
    assert line["id"] == 3 and line["frames"] == 3 and line["reason"] is None
    json.dumps(line)    # a JSON line, numbers and all


def test_with_the_map_prior_it_reports_the_offset():
    ex, ey = _map_xy((2.0, 0.0))
    near = {"edge_mid_map": (ex, ey), "heading_map_rad": 0.5, "riser_m": 0.164, "width_m": 1.2, "steps": 12}
    session = StairSession(_request(prior=near), CFG, now=0.0)
    for k in range(3):
        session.add(_lidar_frame(*_up_scene(), seed=k), None, POSE, captured_at=0.0)
    det, _ = session.answer(0.0)
    assert det["confirmed"] and det["prior_offset"]["agrees"]
    # the map 0.4 m short along the flight: found, and said
    c, s = math.cos(0.5), math.sin(0.5)
    off = dict(near, edge_mid_map=(ex - 0.4 * c, ey - 0.4 * s))
    session = StairSession(_request(prior=off), CFG, now=0.0)
    for k in range(3):
        session.add(_lidar_frame(*_up_scene(), seed=k), None, POSE, captured_at=0.0)
    det, _ = session.answer(0.0)
    assert det is not None and not det["prior_offset"]["agrees"]
    assert det["prior_offset"]["along_m"] == pytest.approx(0.4, abs=0.08)
    assert "along" in det["prior_offset"]["reason"]


def test_the_other_direction_is_not_an_answer():
    session = StairSession(_request(direction="down", timeout_s=1.0), CFG, now=0.0)
    for k in range(3):
        session.add(_lidar_frame(*_up_scene(), seed=k), None, POSE, captured_at=0.0)
    assert not session.done(0.9) and session.done(1.0)
    assert session.answer(1.0) == (None, "not_seen")


def test_unconfirmed_at_the_timeout_is_a_hint():
    session = StairSession(_request(timeout_s=1.0), CFG, now=0.0)
    for k in range(2):
        session.add(_lidar_frame(*_up_scene(), seed=k), None, POSE, captured_at=0.0)
    assert not session.done(0.5) and session.done(1.0)
    det, _ = session.answer(1.0)
    assert det is not None and not det["confirmed"]


def test_no_frames_says_why():
    session = StairSession(_request(timeout_s=1.0), CFG, now=0.0)
    assert session.answer(1.0) == (None, "no_lidar")
    session.skip("no map pose at the cloud's time")
    assert session.answer(1.0) == (None, "no map pose at the cloud's time")


def _down_scene():
    return (down_flight_surfaces((2.0, 0.0), 0.0, riser=0.164, tread=0.30, steps=12),)


def test_a_down_flight_from_the_top_with_the_prior_is_its_edge_and_the_prior_s_step():
    ex, ey = _map_xy((2.0, 0.0))
    prior = {"edge_mid_map": (ex, ey), "heading_map_rad": sd._wrap(0.5 + math.pi), "riser_m": 0.164,
             "tread_m": 0.30, "width_m": 1.2, "steps": 12}
    session = StairSession(_request(direction="down", prior=prior), CFG, now=0.0)
    for k in range(3):
        session.add(_lidar_frame(*_down_scene(), seed=k), _accel_level(), POSE, captured_at=0.0)
    det, _ = session.answer(0.0)
    assert det["confirmed"] and det["direction"] == "down"
    assert det["edge_mid_map"] == pytest.approx([ex, ey], abs=0.05)
    assert det["riser_m"] == pytest.approx(0.164) and det["tread_m"] == pytest.approx(0.30)
    assert det["steps_seen"] == 0 and det["prior_offset"]["agrees"]
    # without the prior's tread the step is not known: no answer, and why
    no_tread = dict(prior, tread_m=None)
    session = StairSession(_request(direction="down", prior=no_tread, timeout_s=1.0), CFG, now=0.0)
    for k in range(3):
        session.add(_lidar_frame(*_down_scene(), seed=k), None, POSE, captured_at=0.0)
    assert session.answer(1.0) == (None, "drop edge seen, the prior has no riser_m and tread_m")


def test_a_bare_drop_edge_without_a_prior_is_not_an_answer():
    session = StairSession(_request(direction="down", timeout_s=1.0), CFG, now=0.0)
    for k in range(3):
        session.add(_lidar_frame(*_down_scene(), seed=k), None, POSE, captured_at=0.0)
    assert session.answer(1.0) == (None, "drop edge seen, no step measured (no prior)")


def test_a_depth_cloud_is_fused_when_the_lidar_sees_nothing():
    """The lidar's frame holds only floor; the depth camera (any frame TF
    puts in base_link -- here 0.3 m under the lidar's level) sees the flight."""
    f = Flight(start_xy=(2.0, 0.0), heading=0.0)
    floor_only = _lidar_frame(floor_around(f))
    depth = body_scan(*_up_scene(), sensor_xyz=(0.3, 0.0, 0.45), sensor_pitch_deg=30.0) - [0.0, 0.0, 0.3]
    session = StairSession(_request(), CFG, now=0.0)
    for _ in range(3):
        session.add(floor_only, None, POSE, captured_at=0.0, depth_body=depth, depth_origin=(0.3, 0.0, 0.15))
    det, _ = session.answer(0.0)
    assert det is not None and det["source"] == "depth" and det["confirmed"]
    assert det["edge_mid_map"] == pytest.approx(list(_map_xy((2.0, 0.0))), abs=0.08)


# --- THE ODOMETRY FRAME (2026-12-14: lost on PICT's landing, 0 of 8 for flight 2) ----------------------


CALLER = (-4.0, -5.0, 1.2)    # where the line-up says the robot stands, in the prior's frame (odometry)


def _odom_request(prior, pose=CALLER, **kw):
    return dict(_request(prior=prior, **kw), frame="odom", pose=list(pose))


def _caller_prior(along=0.0, lateral=0.0, dyaw_deg=0.0):
    """Flight's true edge (body (2, 0), heading 0) in the caller's frame,
    moved `along` / `lateral` in the flight's axes and turned `dyaw_deg`."""
    x, y = _map_xy((2.0 + along, lateral), CALLER)
    return {"edge_mid_map": (x, y), "heading_map_rad": CALLER[2] + math.radians(dyaw_deg), "riser_m": 0.164,
            "width_m": 1.2, "steps": 12}


def test_an_odom_frame_line_parses_and_needs_the_callers_pose():
    got = _line(frame="odom", pose=[1.0, 2.0, 0.5])["detect_stairs"]
    assert got["frame"] == "odom" and got["pose"] == [1.0, 2.0, 0.5]
    assert "frame" not in _line()["detect_stairs"]              # the map frame's line is as it was
    assert "pose" in _line(frame="odom")
    assert "pose" in _line(frame="odom", pose=[1.0, 2.0])
    assert "pose" in _line(frame="odom", pose=[1.0, float("nan"), 0.0])
    assert "frame" in _line(frame="base_link", pose=[1.0, 2.0, 0.5])


def test_in_the_odom_frame_a_lidar_only_robot_answers_in_the_callers_frame():
    """No camera: the lidar alone, the robot placed by odom (POSE), nothing
    by the map; the answer is in the caller's frame, where the prior was."""
    session = StairSession(_odom_request(_caller_prior()), CFG, now=0.0)
    for k in range(3):
        session.add(_lidar_frame(*_up_scene(), seed=k), _accel_level(), POSE, captured_at=0.5 * k)
    det, reason = session.answer(now=1.2)
    assert reason is None and det["confirmed"] and det["source"] == "lidar" and det["camera"] is None
    ex, ey = _map_xy((2.0, 0.0), CALLER)
    assert det["edge_mid_map"] == pytest.approx([ex, ey], abs=0.06)
    assert det["heading_map_rad"] == pytest.approx(CALLER[2], abs=math.radians(2.5))
    assert det["prior_offset"]["agrees"]


@pytest.mark.parametrize("along,lateral,dyaw", [(0.3, 0.0, 0.0), (0.0, -0.3, 0.0), (0.0, 0.0, 10.0),
                                                (-0.2, 0.2, -10.0)])
def test_in_the_odom_frame_a_drifted_prior_is_corrected_not_trusted(along, lateral, dyaw):
    """Odometry up to ~0.3 m / 10 deg off: the detection is the real edge,
    not the prior, and it agrees within the odometry frame's tolerance (the
    map frame's 0.2 m / 8 deg would call some of these another staircase)."""
    session = StairSession(_odom_request(_caller_prior(along, lateral, dyaw)), CFG, now=0.0)
    for k in range(3):
        session.add(_lidar_frame(*_up_scene(), seed=k), _accel_level(), POSE, captured_at=0.5 * k)
    det, _ = session.answer(now=1.2)
    assert det is not None and det["confirmed"] and det["prior_offset"]["agrees"]
    ex, ey = _map_xy((2.0, 0.0), CALLER)
    assert det["edge_mid_map"] == pytest.approx([ex, ey], abs=0.06)
    assert det["heading_map_rad"] == pytest.approx(CALLER[2], abs=math.radians(2.5))


def test_in_the_odom_frame_a_prior_off_the_flight_finds_nothing():
    """A prior 1.5 m to the side of the flight (outside the detector's 1.2 m
    window): nothing -- a detection is never invented round a wrong prior."""
    session = StairSession(_odom_request(_caller_prior(lateral=1.5)), CFG, now=0.0)
    for k in range(3):
        session.add(_lidar_frame(*_up_scene(), seed=k), _accel_level(), POSE, captured_at=0.5 * k)
    det, reason = session.answer(now=1.2)
    assert det is None and reason == "not_seen"


def test_in_the_odom_frame_no_odom_pose_is_no_frame_and_no_answer():
    session = StairSession(_odom_request(_caller_prior()), CFG, now=0.0)
    session.skip("no odom pose at the cloud's time")
    det, reason = session.answer(now=1.2)
    assert det is None and reason == "no odom pose at the cloud's time"


def test_the_relay_looks_up_odom_not_the_map_for_an_odom_request():
    body = SOURCE.split("def stair_frame")[1].split("def stair_pick_camera")[0]
    assert 'parent = ODOM_FRAME if session.frame == "odom" else MAP_FRAME' in body
    assert "stair_pose_at(stamp, parent)" in body and "stair_pose_latest(parent)" in body
