"""The robot's own cameras in the stairs detector (2026-12-13): the depth
frame converter, the camera config (off unless NAV_CAMERA_SOURCES names
robot), the camera choice, fusion with depth standing in for the lidar, and
StairSession fed real depth frames from the 2026-11-20 PICT survey bag
(tests/fixtures/stair_depth_frames_20261120.npz: the front module, every 4th
pixel of 640x480 -- what the relay's stride 4 reads -- 6 frames of the one
real flight, 3 of the couch that once read as a flight, 2 of the glossy floor
that once read as a drop, and two of the module's colour JPEGs)."""
import dataclasses
import math
import pathlib

import numpy as np
import pytest

import stair_camera as sc
import stair_detector as sd
from nav_relay_process import StairSession, stair_camera_config, stair_depth_camera, stair_mount_config
from stair_synth import Flight, body_scan, flight_surfaces, floor_around, render_gray, stair_shaded_surfaces

FIXTURE = pathlib.Path(__file__).parent / "fixtures" / "stair_depth_frames_20261120.npz"
LIDAR_CFG = stair_mount_config({})
LIDAR_MOUNT = sd.SensorMount(x=LIDAR_CFG["x"], y=LIDAR_CFG["y"], roll=math.radians(LIDAR_CFG["roll_deg"]),
                             pitch=math.radians(LIDAR_CFG["pitch_deg"]))
FRONT = stair_depth_camera(stair_camera_config({"NAV_CAMERA_SOURCES": "robot"})[0])
POSE = (3.0, 1.0, 0.5)


def _map_xy(xy, pose=POSE):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0] + c * xy[0] - s * xy[1], pose[1] + s * xy[0] + c * xy[1])


def _lidar_frame(*clouds):
    """A backpack lidar scan (floor at z = 0) in the lidar's own frame."""
    at = (LIDAR_CFG["x"], LIDAR_CFG["y"], LIDAR_CFG["height"])
    body = body_scan(*clouds, sensor_xyz=at, sensor_pitch_deg=LIDAR_CFG["pitch_deg"])
    return (body - np.array(at)) @ LIDAR_MOUNT.rotation()


def _request(direction="up", prior=None, timeout_s=5.0):
    return {"id": 3, "direction": direction, "timeout_s": timeout_s, "floor_z_m": 0.0, "prior": prior}


def render_depth(points_body, camera, shape=(120, 160)):
    """A 16UC1 depth image (millimetres, 0 = no return) of floor-referenced
    body points, z-buffered, each point splatted over 3x3 pixels."""
    h, w = shape
    uvz = sc.project_points(points_body, camera.intrinsics_at(w, h), camera.mount)
    uvz = uvz[(uvz[:, 2] > 0.1) & np.isfinite(uvz).all(axis=1)]
    img = np.full((h, w), np.inf)
    u, v = np.round(uvz[:, 0]).astype(int), np.round(uvz[:, 1]).astype(int)
    for du in (-1, 0, 1):
        for dv in (-1, 0, 1):
            uu, vv = u + du, v + dv
            m = (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h)
            np.minimum.at(img, (vv[m], uu[m]), uvz[m, 2])
    return np.where(np.isfinite(img), np.round(img * 1000.0), 0).astype("<u2")


def _cloud(img, camera=FRONT):
    return sc.depth_frame_cloud(img.shape[1], img.shape[0], "16UC1", img.tobytes(), camera, stride=1)


def _scene_depth(f):
    return render_depth(np.vstack([flight_surfaces(f, spacing=0.01), floor_around(f, spacing=0.01)]), FRONT)


# --- the converter -------------------------------------------------------------------------------


def test_a_flat_floor_lands_at_z_zero_in_base_link():
    img = render_depth(floor_around(Flight(start_xy=(9.0, 0.0), heading=0.0), spacing=0.01), FRONT)
    pts, origin = _cloud(img)
    assert origin == pytest.approx([0.30, 0.0, 0.29])
    near = pts[np.hypot(pts[:, 0], pts[:, 1]) < 3.0]
    assert len(near) > 1000
    assert np.median(near[:, 2]) == pytest.approx(0.0, abs=0.01)
    assert np.percentile(np.abs(near[:, 2]), 95) < 0.03
    assert near[:, 0].min() > 0.5                      # nothing behind or under the camera


def test_only_complete_16bit_depth_frames_are_read():
    img = np.full((120, 160), 1500, "<u2")
    assert sc.depth_frame_cloud(160, 120, "32FC1", img.tobytes(), FRONT) is None
    assert sc.depth_frame_cloud(160, 120, "16UC1", img.tobytes()[:-2], FRONT) is None
    assert sc.depth_frame_cloud(0, 120, "16UC1", b"", FRONT) is None
    assert sc.depth_frame_cloud(160, 120, "mono16", img.tobytes(), FRONT) is not None


def test_padded_rows_and_big_endian_read_the_same():
    img = (np.arange(120 * 160) % 3000 + 500).astype("<u2").reshape(120, 160)
    padded = np.zeros((120, 170), "<u2")
    padded[:, :160] = img
    assert np.array_equal(sc.depth_image(160, 120, "16UC1", padded.tobytes(), step=340), img)
    assert np.array_equal(sc.depth_image(160, 120, "16UC1", img.astype(">u2").tobytes(), big_endian=True), img)


def test_intrinsics_scale_with_the_image_and_come_from_camera_info():
    k = FRONT.intrinsics_at(160, 120)
    assert (k.fx, k.cx) == pytest.approx((FRONT.intrinsics.fx / 4, FRONT.intrinsics.cx / 4))
    cam = sc.camera_with_info(FRONT, [600.0, 0, 320.0, 0, 590.0, 240.0, 0, 0, 1], 640, 480)
    assert (cam.intrinsics.fx, cam.intrinsics.fy, cam.size) == (600.0, 590.0, (640, 480))
    assert sc.camera_with_info(FRONT, [0.0] * 9, 640, 480) is FRONT
    assert sc.camera_with_info(FRONT, None, 640, 480) is FRONT


# --- config: off unless the one camera switch names robot -----------------------------------------


@pytest.mark.parametrize("env", [{}, {"NAV_CAMERA_SOURCES": "off"}, {"NAV_CAMERA_SOURCES": "external"},
                                 {"NAV_CAMERA_SOURCES": "robot", "STAIR_CAMERAS": "off"},
                                 {"STAIR_CAMERAS": "front,rear"}])
def test_no_robot_cameras_unless_asked(env):
    assert stair_camera_config(env) == []


def test_front_by_default_rear_when_named_and_mounts_from_the_environment():
    assert [c["name"] for c in stair_camera_config({"NAV_CAMERA_SOURCES": "robot,external"})] == ["front"]
    front, rear = stair_camera_config({"NAV_CAMERA_SOURCES": "robot", "STAIR_CAMERAS": "front, rear",
                                       "STAIR_CAMERA_FRONT_HEIGHT_M": "0.31", "STAIR_CAMERA_FRONT_PITCH_DEG": "nan",
                                       "STAIR_CAMERA_REAR_X_M": "-0.4", "STAIR_CAMERA_REAR_YAW_DEG": "bad"})
    assert front["depth"] == "/camera/camera2/image_depth" and rear["depth"] == "/camera/camera3/image_depth"
    assert front["height"] == 0.31 and front["pitch_deg"] == 12.4          # bad values: the default
    assert rear["x"] == -0.4 and rear["yaw_deg"] == 180.0
    assert stair_depth_camera(rear).mount.yaw == pytest.approx(math.pi)


def test_the_camera_facing_the_prior_is_read():
    rear = stair_depth_camera(stair_camera_config({"NAV_CAMERA_SOURCES": "robot", "STAIR_CAMERAS": "rear"})[0])
    cams = [FRONT, rear]
    assert sc.pick_camera(cams) is FRONT
    assert sc.pick_camera(cams, (2.0, 0.3)) is FRONT
    assert sc.pick_camera(cams, (-1.5, 0.4)) is rear      # a U-turn landing: the next flight is behind
    assert sc.pick_camera([], (1.0, 0.0)) is None


# --- fusion ---------------------------------------------------------------------------------------


def _det(start=(1.2, 0.0), heading=0.0, conf=0.8):
    f = Flight(start_xy=start, heading=heading)
    d = sd.detect_stairs(body_scan(flight_surfaces(f), floor_around(f)), ground_z=0.0)
    assert d is not None
    return dataclasses.replace(d, confidence=conf)


def test_depth_alone_stands_in_with_its_own_confidence():
    depth = _det(conf=0.6)
    out = sc.fuse(None, depth)
    assert out.source == "depth" and out.detection.confidence == pytest.approx(0.6 * sc.DEPTH_ALONE_CONFIDENCE)
    assert out.note == "depth alone" and out.agree is None
    out = sc.fuse(_det(conf=0.1), depth)
    assert out.source == "depth" and "not confident" in out.note


def test_agreeing_sources_keep_lidar_leading_going_up():
    out = sc.fuse(_det(conf=0.7), _det(start=(1.25, 0.03), conf=0.75))
    assert out.source == "lidar" and out.agree is True and out.note is None


def _prior_for(det):
    return sd.StairPrior(edge_xy=det.edge_xy, heading_rad=det.heading_rad, riser_m=det.riser_m, direction="up")


def test_disagreeing_sources_the_map_breaks_the_tie():
    """The lidar reads a flight 0.6 m off (glass, a tilted landing); depth
    sees it where the map has it."""
    depth = _det(start=(1.2, 0.0), conf=0.6)
    lidar = _det(start=(1.8, 0.4), conf=0.8)
    out = sc.fuse(lidar, depth, prior=_prior_for(depth))
    assert out.source == "depth" and out.agree is False
    assert out.note == "lidar and depth disagree; the map agrees with depth"
    assert out.prior_offset.agrees
    out = sc.fuse(lidar, depth)                        # no map: lidar leads going up, and says so
    assert out.source == "lidar" and out.agree is False and "disagree" in out.note
    far = sd.StairPrior(edge_xy=(5.0, 3.0), heading_rad=1.0, riser_m=0.15, direction="up")
    out = sc.fuse(lidar, depth, prior=far)             # the map agrees with neither: the leader
    assert out.source == "lidar" and "neither" in out.note


def test_rgb_alone_is_a_heading_never_a_position():
    hint = sc.RgbStairHint(heading_rad=0.2, confidence=0.4, lines=5, spread_deg=1.0, image_lines=())
    out = sc.fuse(None, None, hint)
    assert out.detection is None and out.source == "rgb" and out.rgb_heading_rad == 0.2


# --- StairSession: the lidar sees nothing, the robot's depth camera sees the flight -----------------


# A depth module sees nothing nearer than its minimum range; the robot's is
# not measured, so the tests cut returns under 0.3 m (a typical figure).
MIN_RANGE_M = 0.3


def _landing_flight(riser_from_base_link_m):
    return Flight(start_xy=(riser_from_base_link_m, 0.0), heading=0.0, riser=0.165, tread=0.30, steps=10,
                  width=1.2)


@pytest.mark.parametrize("riser_m_ahead", [0.75, 0.93, 1.2])
def test_lidar_not_seen_depth_camera_sees_the_flight_on_the_approach(riser_m_ahead):
    """2026-12-13 20:40, rover-jetson: from the PICT 2F-3F landing the lidar
    saw nothing of flight 2 (detect_stairs 9-12 "not_seen"), likely because
    the first riser was inside its blind patch (under ~1.4 m ahead of
    base_link). The front depth camera sits lower and sees nearer: with the
    riser 0.75-1.2 m ahead of base_link (0.45-0.9 m ahead of the camera) it
    must find the flight alone, and its answer must name it. (At the 0.55 m
    standoff itself it cannot: the next test.)"""
    f = _landing_flight(riser_m_ahead)
    img = _scene_depth(f)
    img[img < MIN_RANGE_M * 1000] = 0
    floor_only = _lidar_frame(floor_around(f))          # what "not_seen" looked like to the detector
    session = StairSession(_request(), LIDAR_CFG, now=0.0)
    for k in range(3):
        pts, origin = _cloud(img)
        session.add(floor_only, None, POSE, captured_at=0.5 * k, depth_body=pts, depth_origin=origin,
                    depth_ground_z=0.0, camera=FRONT)
    assert session.seen == {"lidar": 0, "depth": 3}
    det, reason = session.answer(1.0)
    assert reason is None and det["confirmed"]
    assert det["source"] == "depth" and det["camera"] == "front"
    assert det["edge_mid_map"] == pytest.approx(list(_map_xy(f.start_xy)), abs=0.08)
    assert det["riser_m"] == pytest.approx(0.165, abs=0.02) and det["tread_m"] == pytest.approx(0.30, abs=0.03)
    assert "depth 3/3" in session.summary()


@pytest.mark.parametrize("riser_m_ahead", [0.43, 0.55])
def test_at_the_standoff_itself_the_camera_is_too_close(riser_m_ahead):
    """A known limit, kept visible: at the line-up's standoff (body centre
    0.43-0.55 m before the riser) the riser is 0.13-0.25 m ahead of the
    camera, under its minimum range, and three risers are not in view
    face-on. The answer is "not seen" from either sensor -- the detection
    has to be asked for on the approach (guide 23 section 000)."""
    img = _scene_depth(_landing_flight(riser_m_ahead))
    img[img < MIN_RANGE_M * 1000] = 0
    session = StairSession(_request(timeout_s=1.0), LIDAR_CFG, now=0.0)
    for _ in range(3):
        pts, origin = _cloud(img)
        session.add(None, None, POSE, captured_at=0.0, depth_body=pts, depth_origin=origin, depth_ground_z=0.0,
                    camera=FRONT)
    assert session.answer(1.0) == (None, "not_seen")


def test_a_camera_frame_alone_counts_when_there_is_no_lidar_cloud():
    img = _scene_depth(Flight(start_xy=(1.2, 0.0), heading=0.0))
    session = StairSession(_request(), LIDAR_CFG, now=0.0)
    for k in range(3):
        pts, origin = _cloud(img)
        session.add(None, None, POSE, captured_at=float(k), depth_body=pts, depth_origin=origin,
                    depth_ground_z=0.0, camera=FRONT)
    det, _ = session.answer(3.0)
    assert det["confirmed"] and det["source"] == "depth" and session.lidar_frames == 0


def test_without_camera_frames_the_answer_is_as_before():
    f = Flight(start_xy=(2.0, 0.0), heading=0.0)
    session = StairSession(_request(), LIDAR_CFG, now=0.0)
    for _ in range(3):
        session.add(_lidar_frame(flight_surfaces(f), floor_around(f)), None, POSE, captured_at=0.0)
    det, _ = session.answer(0.0)
    assert det["source"] == "lidar" and det["camera"] is None and det["confirmed"]
    assert session.summary() == "lidar 3/3"


def test_rgb_alone_is_reported_in_the_reason_never_as_a_detection():
    f = Flight(start_xy=(1.2, 0.0), heading=0.0, steps=8, width=1.4)
    gray = render_gray(stair_shaded_surfaces(f), FRONT.intrinsics, FRONT.mount, noise=3.0)
    session = StairSession(_request(timeout_s=1.0), LIDAR_CFG, now=0.0)
    for _ in range(3):
        session.add(_lidar_frame(floor_around(f)), None, POSE, captured_at=0.0, rgb_gray=gray, camera=FRONT)
    det, reason = session.answer(1.0)
    assert det is None and reason.startswith("not_seen; rgb edges only")
    assert session.rgb_hints == 3


# --- real frames: the 2026-11-20 PICT survey's front depth module ------------------------------------


@pytest.fixture(scope="module")
def frames():
    z = np.load(FIXTURE)
    cam = dataclasses.replace(FRONT, intrinsics=sc.CameraIntrinsics(*(float(v) for v in z["K640"])))
    return z, cam


def test_real_flight_frames_confirm_without_the_lidar(frames):
    """The one real flight (guide 23: 2.80-2.86 m ahead, riser 0.149-0.163,
    tread 0.218-0.233) from depth alone, the lidar seeing only floor."""
    z, cam = frames
    flight = [d for d, k in zip(z["depth"], z["kind"], strict=True) if k == "flight"]
    floor_only = _lidar_frame(floor_around(Flight(start_xy=(9.0, 0.0), heading=0.0)))
    session = StairSession(_request(), LIDAR_CFG, now=0.0)
    for k, img in enumerate(flight):
        pts, origin = _cloud(img, cam)
        session.add(floor_only, None, (0.0, 0.0, 0.0), captured_at=0.1 * k, depth_body=pts, depth_origin=origin,
                    depth_ground_z=0.0, camera=cam)
    assert session.seen["depth"] >= 4 and session.seen["lidar"] == 0
    det, reason = session.answer(1.0)
    assert reason is None and det["confirmed"] and det["source"] == "depth" and det["camera"] == "front"
    assert math.hypot(*det["edge_mid_map"]) == pytest.approx(2.83, abs=0.08)
    assert 0.145 <= det["riser_m"] <= 0.165 and 0.21 <= det["tread_m"] <= 0.235
    assert det["confidence"] < 0.5                     # depth alone: its own, scaled confidence


@pytest.mark.parametrize("kind", ["couch", "glossy"])
def test_real_couch_and_glossy_floor_are_not_stairs(frames, kind):
    z, cam = frames
    imgs = [d for d, k in zip(z["depth"], z["kind"], strict=True) if k == kind]
    assert imgs
    for direction in ("up", "down"):
        session = StairSession(_request(direction=direction), LIDAR_CFG, now=0.0)
        for img in imgs:
            pts, origin = _cloud(img, cam)
            session.add(None, None, (0.0, 0.0, 0.0), captured_at=0.0, depth_body=pts, depth_origin=origin,
                        depth_ground_z=0.0, camera=cam)
        assert session.answer(1.0)[0] is None, (kind, direction)


def test_real_colour_frame_hint_agrees_with_real_depth(frames):
    """The same module's colour JPEG at 1030.71 s: its edge family's heading
    agrees with depth's (mod 180) within 5 deg, so fuse lets it refine."""
    if sc.jpeg_decoder() is None:
        pytest.skip("no JPEG decoder (OpenCV or Pillow) on this host: the RGB hint is skipped, as on the robot")
    z, cam = frames
    hint = sc.rgb_hint_from_jpeg(z["jpeg0"].tobytes(), cam)
    flight = [d for d, k, t in zip(z["depth"], z["kind"], z["t"], strict=True)
              if k == "flight" and abs(t - 1030.71) < 0.02]
    pts, origin = _cloud(flight[0], cam)
    depth = sd.detect_stairs(pts, ground_z=0.0, sensor_xy=tuple(origin[:2]), sensor_z=origin[2],
                             params=sc.DEPTH_DETECTOR_PARAMS)
    assert hint is not None and depth is not None
    d = (hint.heading_rad - depth.heading_rad) % math.pi
    assert math.degrees(min(d, math.pi - d)) <= 5.0
    out = sc.fuse(None, depth, hint)
    assert out.rgb_used and out.source == "depth"


def test_decode_gray_is_none_for_bytes_that_are_not_an_image():
    assert sc.decode_gray(b"not a jpeg") is None
