"""RGB staircase hint and sensor fusion (2026-12-12; design section 4).

An RGB image alone gives no metric position. What it does give is the
DIRECTION of the stair edges: every nosing is a horizontal 3-D line
perpendicular to the ascent heading, and a flight shows several of them,
parallel in 3-D (in the image they converge under perspective, which is why
they are compared after back-projection, not by image angle).

`rgb_stair_hint` finds near-horizontal straight edges (numpy Sobel + a Hough
vote, no OpenCV: it is not in requirements.txt), back-projects each through
the intrinsics and the camera's pose to the horizontal 3-D direction it can
only be, and looks for a family of >= `min_lines` lines that agree. It
returns the heading (modulo 180 deg, chosen to point away from the camera:
an image cannot tell up from down) and a confidence capped at 0.5.

Elevation filter: a horizontal 3-D line seen at a small elevation angle
(close to the camera's own height, or far off) back-projects to a plane that
is nearly horizontal, and the direction recovered from it swings with every
pixel of error -- at 2 deg a one-pixel tilt is several degrees of heading,
and the horizon, ceiling edges and far furniture all sit there. Lines whose
elevation |e| is under `min_elevation_deg` are dropped and the rest are
weighted by sin|e|. A stair edge the robot is about to climb is seen well
below the camera (2 m ahead of a 0.6 m camera: -17 deg, the first nosing
nearer -30 deg). The lidar path needs no such filter: it measures heights
directly and does not recover directions from angles.

`fuse` picks the best metric source and lets RGB refine only the heading,
and only when it agrees; RGB alone never produces a position. Direction-
weighted: going UP, risers face the camera and their edges are sharp, so
lidar leads and RGB refines at full weight; going DOWN, only nosings and
shadowed treads face the camera (RGB edges fuzzy, often absent) while a
camera tipped down sees the treads in depth, which the lidar cannot from
the top floor (it sees only the drop edge) -- so depth leads, RGB refines
at a third of its weight, and an agreeing lidar drop edge still places the
edge.

Standing in for the lidar (2026-12-13). The robot's own depth modules
(front `camera2`, rear `camera3`: 640x480 16UC1 millimetres, with a colour
image from the same module) are turned into the detector's input here:
`depth_frame_cloud` takes one raw frame (width, height, encoding, bytes, as
both the SDK's DDS Image and ROS's sensor_msgs/Image carry it) and a
`DepthCamera` (intrinsics at the image's own size, the camera link's pose in
base_link with z its height over the floor) and returns the cloud in that
floor-referenced body frame. `fuse` then lets depth stand in when the lidar
has nothing usable -- with its confidence scaled by DEPTH_ALONE_CONFIDENCE,
because depth alone has been checked on one real flight -- and, when lidar
and depth both see a flight but disagree, lets the map prior break the tie
(neither or both agreeing with the map: the direction's leader, as before).
RGB alone still never gives a position: `source` "rgb" with no detection.
`rgb_hint_from_jpeg` decodes the module's colour JPEG with whatever decoder
the host has (OpenCV, then Pillow; neither is in requirements.txt) and
returns None without one.

Cameras are an optional add-on: nothing here is required by the lidar path.
numpy only (a JPEG decoder optional).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import List, Optional, Sequence, Tuple

import numpy as np

from stair_detector import (OPTICAL_TO_LINK, DetectorParams, PriorOffset, SensorMount, StairDetection, StairPrior,
                            _prior_offset, depth_to_points)

# detect_stairs' parameters for a depth camera's cloud (2026-12-12, first
# real frames: the 2026-11-20 PICT survey's front depth module, 640x480 at
# ~9 Hz). An up flight needs 3 consecutive risers seen face-on: a couch's
# base and back otherwise fit as a 4-step flight 1.4 m ahead
# (stair_detector.DetectorParams.min_riser_faces).
DEPTH_DETECTOR_PARAMS = replace(DetectorParams(), min_riser_faces=3)


@dataclass(frozen=True)
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float

    def matrix(self) -> np.ndarray:
        return np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]])


@dataclass(frozen=True)
class RgbStairHint:
    heading_rad: float      # perpendicular to the edges, away from the camera, body frame
    confidence: float       # 0..0.5
    lines: int              # edges in the family
    spread_deg: float       # how well the family agrees (std of its 3-D directions)
    image_lines: Tuple[Tuple[float, float, float], ...]  # (theta, rho, votes) in the image


@dataclass(frozen=True)
class FusedStairs:
    detection: Optional[StairDetection]   # metric, or None when no metric source saw stairs
    source: str                           # "lidar" | "depth" | "rgb" (heading only) | "none"
    rgb_heading_rad: Optional[float]      # the RGB hint's heading, when there was one
    rgb_used: bool                        # RGB refined the heading
    prior_offset: Optional[PriorOffset]
    agree: Optional[bool] = None          # lidar and depth both saw a flight: did they agree?
    note: Optional[str] = None            # why the source was chosen, when it was not the plain rule


# Depth alone has been checked on one real flight (5 frames, the 2026-11-20
# PICT survey; guide 23): when it stands in for the lidar its confidence is
# scaled by this. The tracker confirms on hits, not on confidence, so this
# changes what the answer reports and how a depth frame weighs against a
# lidar one in the tracker's average, not whether a depth-only flight confirms.
DEPTH_ALONE_CONFIDENCE = 0.8
# lidar and depth agree when their edges are within this and their headings
# within this (the tracker's own position tolerance, a little looser).
AGREE_EDGE_M = 0.30
AGREE_HEADING_DEG = 10.0

# The robot's depth images (sensor_msgs/Image and the SDK's DDS Image alike).
DEPTH_ENCODINGS = ("16UC1", "mono16")
# The front depth module (camera2) as its camera_info gave it in the
# 2026-11-20 PICT survey bag: 640x480. Used when no camera_info is at hand;
# the rear module (camera3) is assumed the same part.
DEPTH_IMAGE_SIZE = (640, 480)
FRONT_DEPTH_INTRINSICS_640 = (563.163, 561.942, 306.982, 233.186)


@dataclass(frozen=True)
class DepthCamera:
    """One of the robot's depth modules, as the stairs detector reads it.

    mount       the camera LINK's pose in base_link (x forward, z up), its z
                the camera's HEIGHT over the floor the robot stands on (so the
                cloud's floor is z = 0); yaw pi for the rear module
    intrinsics  at `size` (the depth image's own pixels); scaled to any other
    depth_scale metres per raw unit (16UC1: millimetres)"""

    name: str
    mount: SensorMount
    intrinsics: CameraIntrinsics
    size: Tuple[int, int] = DEPTH_IMAGE_SIZE
    depth_scale: float = 0.001

    def intrinsics_at(self, width: int, height: int) -> CameraIntrinsics:
        sx, sy = width / float(self.size[0]), height / float(self.size[1])
        k = self.intrinsics
        if sx == 1.0 and sy == 1.0:
            return k
        return CameraIntrinsics(k.fx * sx, k.fy * sy, k.cx * sx, k.cy * sy)


def depth_image(width: int, height: int, encoding: str, data, *, big_endian: bool = False,
                step: Optional[int] = None) -> Optional[np.ndarray]:
    """A raw depth frame as an (H, W) uint16 array, or None for anything but a
    complete 16UC1 / mono16 frame. `step` is the row length in bytes (ROS's
    Image.step; the robot's is width * 2, the default)."""
    if encoding not in DEPTH_ENCODINGS or int(width) <= 0 or int(height) <= 0:
        return None
    w, h = int(width), int(height)
    row = 2 * w if not step else int(step)
    if data is None or row < 2 * w or len(data) < row * (h - 1) + 2 * w:
        return None
    dt = ">u2" if big_endian else "<u2"
    if row == 2 * w:
        return np.frombuffer(data, dtype=dt, count=w * h).reshape(h, w)
    raw = np.frombuffer(data, dtype=np.uint8, count=row * (h - 1) + 2 * w)
    rows = np.lib.stride_tricks.as_strided(raw, shape=(h, 2 * w), strides=(row, 1))
    return np.ascontiguousarray(rows).view(dt).reshape(h, w)


def camera_with_info(camera: DepthCamera, k, width: int, height: int) -> DepthCamera:
    """The camera with its intrinsics from a camera_info (K row-major, 9
    numbers, at width x height), or unchanged for an unusable one."""
    try:
        fx, cx, fy, cy = float(k[0]), float(k[2]), float(k[4]), float(k[5])
    except (TypeError, ValueError, IndexError):
        return camera
    if not all(math.isfinite(v) for v in (fx, fy, cx, cy)) or fx <= 0 or fy <= 0 or width <= 0 or height <= 0:
        return camera
    return replace(camera, intrinsics=CameraIntrinsics(fx, fy, cx, cy), size=(int(width), int(height)))


def depth_frame_cloud(width: int, height: int, encoding: str, data, camera: DepthCamera, *, stride: int = 4,
                      big_endian: bool = False, step: Optional[int] = None, max_depth: float = 5.0
                      ) -> Optional[Tuple[np.ndarray, np.ndarray]]:
    """One raw depth frame as (points (N, 3), camera origin (3,)) in the
    floor-referenced body frame: base_link's x and y, z up from the floor
    under the robot (the mount's height), NOT levelled -- StairSession levels
    it with the body's roll and pitch when it has them. None when the frame
    is not a depth image this reads (module docstring). Every `stride`-th
    pixel (4: ~19 k points from 640x480); depths beyond `max_depth` are
    dropped (the one real flight was seen at 2.8 m; noise grows with range)."""
    img = depth_image(width, height, encoding, data, big_endian=big_endian, step=step)
    if img is None:
        return None
    k = camera.intrinsics_at(int(width), int(height))
    pts = depth_to_points(img, k.fx, k.fy, k.cx, k.cy, stride=stride, depth_scale=camera.depth_scale,
                          max_depth=max_depth)
    origin = camera.mount.translation()
    body = (pts @ OPTICAL_TO_LINK.T) @ camera.mount.rotation().T + origin
    return body, origin


def pick_camera(cameras: Sequence[DepthCamera], prior_edge_xy=None) -> Optional[DepthCamera]:
    """Which depth camera to read for this request: the one looking most
    nearly at the prior's edge (body frame), or the front one (the first)
    without a prior. One at a time: both depth streams together lose frames
    (2026-11-16) and double the load."""
    if not cameras:
        return None
    if prior_edge_xy is None:
        return cameras[0]

    def off(cam: DepthCamera) -> float:
        bearing = math.atan2(prior_edge_xy[1] - cam.mount.y, prior_edge_xy[0] - cam.mount.x)
        d = bearing - cam.mount.yaw
        return abs(math.atan2(math.sin(d), math.cos(d)))

    return min(cameras, key=off)


def decode_gray(data, *, max_width: int = 320) -> Optional[np.ndarray]:
    """A JPEG as a greyscale uint8 image at most `max_width` wide, with OpenCV
    or else Pillow, whichever the host has; None without either, or for bytes
    neither can read."""
    buf = np.frombuffer(bytes(data), dtype=np.uint8)
    try:
        import cv2  # type: ignore[import-not-found]
    except ImportError:
        cv2 = None
    if cv2 is not None:
        img = cv2.imdecode(buf, cv2.IMREAD_GRAYSCALE)
        if img is None:
            return None
        if img.shape[1] > max_width:
            h = max(1, round(img.shape[0] * max_width / img.shape[1]))
            img = cv2.resize(img, (max_width, h), interpolation=cv2.INTER_AREA)
        return img
    try:
        import io

        from PIL import Image  # type: ignore[import-not-found]
    except ImportError:
        return None
    try:
        im = Image.open(io.BytesIO(buf.tobytes())).convert("L")
    except Exception:  # noqa: BLE001 -- unreadable bytes: no image
        return None
    if im.width > max_width:
        im = im.resize((max_width, max(1, round(im.height * max_width / im.width))))
    return np.asarray(im)


def jpeg_decoder() -> Optional[str]:
    """"cv2", "PIL", or None: what decode_gray would use."""
    for name in ("cv2", "PIL"):
        try:
            __import__(name)
            return name
        except ImportError:
            continue
    return None


def rgb_hint_for(gray: np.ndarray, camera: DepthCamera, *,
                 body_roll_pitch: Tuple[float, float] = (0.0, 0.0)) -> Optional[RgbStairHint]:
    """rgb_stair_hint on the depth module's own colour image, greyscale at any
    scale: its intrinsics are the depth image's, scaled to the image (the
    module's colour and depth share a field of view; how well is unmeasured
    -- RGB only ever nudges a heading)."""
    h, w = gray.shape[:2]
    return rgb_stair_hint(gray, camera.intrinsics_at(w, h), camera.mount, body_roll_pitch=body_roll_pitch)


def rgb_hint_from_jpeg(data, camera: DepthCamera, *,
                       body_roll_pitch: Tuple[float, float] = (0.0, 0.0)) -> Optional[RgbStairHint]:
    gray = decode_gray(data)
    return None if gray is None else rgb_hint_for(gray, camera, body_roll_pitch=body_roll_pitch)


def _sobel(img: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    p = np.pad(img, 1, mode="edge")
    gx = (p[:-2, 2:] + 2 * p[1:-1, 2:] + p[2:, 2:]) - (p[:-2, :-2] + 2 * p[1:-1, :-2] + p[2:, :-2])
    gy = (p[2:, :-2] + 2 * p[2:, 1:-1] + p[2:, 2:]) - (p[:-2, :-2] + 2 * p[:-2, 1:-1] + p[:-2, 2:])
    return gx, gy


def find_horizontal_lines(gray: np.ndarray, *, max_tilt_deg: float = 35.0, theta_step_deg: float = 0.5,
                          rho_step: float = 2.0, edge_quantile: float = 0.92, max_lines: int = 20,
                          min_votes_frac: float = 0.15, max_edge_points: int = 40000,
                          seed: int = 0) -> List[Tuple[float, float, float]]:
    """Straight, near-horizontal edges in a grayscale image: (theta, rho,
    votes) with the line x cos(theta) + y sin(theta) = rho (pixels; theta of
    the NORMAL, so a horizontal line has theta = 90 deg). Only pixels whose
    gradient points near-vertically vote, so a vertical door frame does not."""
    g = np.asarray(gray, dtype=float)
    if g.ndim == 3:
        g = g.mean(axis=2)
    gx, gy = _sobel(g)
    mag = np.hypot(gx, gy)
    thr = np.quantile(mag, edge_quantile)
    if thr <= 0:
        return []
    grad_ang = np.degrees(np.arctan2(gy, gx))           # normal direction of the edge
    near_vertical_normal = np.abs(np.abs(grad_ang) - 90.0) <= max_tilt_deg
    ys, xs = np.nonzero((mag >= thr) & near_vertical_normal)
    if len(xs) < 20:
        return []
    if len(xs) > max_edge_points:
        idx = np.random.default_rng(seed).choice(len(xs), max_edge_points, replace=False)
        xs, ys = xs[idx], ys[idx]
    thetas = np.radians(np.arange(90.0 - max_tilt_deg, 90.0 + max_tilt_deg + 1e-9, theta_step_deg))
    diag = math.hypot(*g.shape)
    n_rho = int(2 * diag / rho_step) + 1
    acc = np.zeros((len(thetas), n_rho), dtype=np.int64)
    for i, th in enumerate(thetas):
        rho = xs * math.cos(th) + ys * math.sin(th)
        ri = ((rho + diag) / rho_step).astype(np.int64)
        acc[i] = np.bincount(ri, minlength=n_rho)[:n_rho]
    lines = []
    floor_votes = max(15, min_votes_frac * acc.max())
    work = acc.copy()
    for _ in range(max_lines):
        i, j = np.unravel_index(int(np.argmax(work)), work.shape)
        votes = work[i, j]
        if votes < floor_votes:
            break
        lines.append((float(thetas[i]), float(j * rho_step - diag), float(votes)))
        # suppress the neighbourhood (same edge, thick or slightly bent)
        work[max(0, i - 6):i + 7, max(0, j - 4):j + 5] = 0
    return lines


def _line_direction_3d(theta: float, rho: float, k: np.ndarray, r_body_cam: np.ndarray) -> Optional[np.ndarray]:
    """The horizontal body-frame direction a horizontal 3-D line seen as this
    image line must have: perpendicular to the back-projected plane's normal
    and to gravity."""
    line = np.array([math.cos(theta), math.sin(theta), -rho])
    n_cam = k.T @ line                      # plane through the camera centre (optical frame)
    n_body = r_body_cam @ (OPTICAL_TO_LINK @ n_cam)
    d = np.cross(n_body, np.array([0.0, 0.0, 1.0]))
    norm = float(np.linalg.norm(d))
    if norm < 1e-6:
        return None                          # the plane is horizontal: the line is the horizon
    return d / norm


def line_elevation_deg(theta: float, rho: float, k: np.ndarray, r_body_cam: np.ndarray) -> float:
    """The elevation (signed, deg; negative below the camera) at which a
    horizontal 3-D line seen as this image line lies, seen square on: the
    tilt of the plane through the camera that contains it."""
    line = np.array([math.cos(theta), math.sin(theta), -rho])
    n_body = r_body_cam @ (OPTICAL_TO_LINK @ (k.T @ line))
    n = n_body / max(float(np.linalg.norm(n_body)), 1e-12)
    tilt = math.degrees(math.acos(min(1.0, abs(float(n[2])))))
    # below the camera when the image line passes under the principal point's
    # horizon: test the line's own midpoint ray
    c, s_ = math.cos(theta), math.sin(theta)
    u0, v0 = c * rho, s_ * rho                   # the line's point nearest the image origin
    ray = r_body_cam @ (OPTICAL_TO_LINK @ (np.linalg.inv(k) @ np.array([u0, v0, 1.0])))
    return -tilt if ray[2] < 0 else tilt


def rgb_stair_hint(gray: np.ndarray, intrinsics: CameraIntrinsics, mount: SensorMount, *,
                   body_roll_pitch: Tuple[float, float] = (0.0, 0.0), min_lines: int = 3,
                   family_tol_deg: float = 6.0, min_elevation_deg: float = 3.0) -> Optional[RgbStairHint]:
    """A staircase heading from parallel horizontal edges, or None. `mount`
    is the camera LINK's pose in base_link (x forward, not optical). Lines
    under `min_elevation_deg` of elevation are dropped, the rest weighted by
    sin|elevation| (module docstring)."""
    from stair_detector import _level_body_rotation, rotation_rpy

    lines = find_horizontal_lines(gray)
    if len(lines) < min_lines:
        return None
    r_world_body = rotation_rpy(*body_roll_pitch)
    r_level_body = _level_body_rotation(r_world_body)
    r_level_cam = r_level_body @ mount.rotation()
    k_mat = intrinsics.matrix()
    dirs = []
    for theta, rho, votes in lines:
        elev = line_elevation_deg(theta, rho, k_mat, r_level_cam)
        if abs(elev) < min_elevation_deg:
            continue                         # ill-conditioned: the horizon, a far edge, camera height
        votes = votes * math.sin(math.radians(min(abs(elev), 30.0))) / math.sin(math.radians(30.0))
        d = _line_direction_3d(theta, rho, k_mat, r_level_cam)
        if d is not None:
            # a direction modulo 180 deg, as a doubled angle
            dirs.append((math.atan2(d[1], d[0]), votes, (theta, rho, votes)))
    if len(dirs) < min_lines:
        return None
    angles = np.array([a for a, _, _ in dirs])
    votes = np.array([v for _, v, _ in dirs])
    best = None
    for a0 in angles:
        diff = np.degrees(np.abs(np.angle(np.exp(2j * (angles - a0))))) / 2.0
        member = diff <= family_tol_deg
        score = votes[member].sum()
        if member.sum() >= min_lines and (best is None or score > best[0]):
            best = (score, member)
    if best is None:
        return None
    member = best[1]
    z = np.sum(votes[member] * np.exp(2j * angles[member]))
    edge_dir = float(np.angle(z)) / 2.0
    spread = float(np.degrees(np.sqrt(np.average(
        (np.angle(np.exp(2j * (angles[member] - edge_dir))) / 2.0) ** 2, weights=votes[member]))))
    heading = edge_dir + math.pi / 2
    # away from the camera: the camera looks along its own x in the body frame
    look = r_level_cam @ np.array([1.0, 0.0, 0.0])
    if math.cos(heading) * look[0] + math.sin(heading) * look[1] < 0:
        heading += math.pi
    heading = math.atan2(math.sin(heading), math.cos(heading))
    n = int(member.sum())
    conf = min(0.5, 0.1 * n) * max(0.0, 1.0 - spread / (2 * family_tol_deg))
    return RgbStairHint(heading_rad=heading, confidence=float(conf), lines=n, spread_deg=spread,
                        image_lines=tuple(d[2] for d, m in zip(dirs, member, strict=True) if m))


def _heading_mod_pi_diff(a: float, b: float) -> float:
    d = (a - b) % math.pi
    return min(d, math.pi - d)


def _metric_agree(a: StairDetection, b: StairDetection, *, edge_m: float = AGREE_EDGE_M,
                  heading_deg: float = AGREE_HEADING_DEG) -> bool:
    dh = math.degrees(abs(math.atan2(math.sin(a.heading_rad - b.heading_rad), math.cos(a.heading_rad - b.heading_rad))))
    return (a.direction == b.direction and dh <= heading_deg
            and math.hypot(a.edge_xy[0] - b.edge_xy[0], a.edge_xy[1] - b.edge_xy[1]) <= edge_m)


def fuse(lidar: Optional[StairDetection], depth: Optional[StairDetection],
         rgb: Optional[RgbStairHint] = None, prior: Optional[StairPrior] = None, *,
         min_metric_confidence: float = 0.25, rgb_agree_deg: float = 8.0,
         rgb_weight: float = 0.25, depth_alone: float = DEPTH_ALONE_CONFIDENCE) -> FusedStairs:
    """The best detection of the frame, direction-weighted (module
    docstring).

    One metric source: it is used. Depth standing in for the lidar (the lidar
    saw nothing, or nothing confident enough) keeps its own detection with
    its confidence scaled by `depth_alone`.

    Both, agreeing (edges within AGREE_EDGE_M, headings within
    AGREE_HEADING_DEG): going up lidar leads, going down depth leads, and the
    other wins only when clearly more confident (by 0.2); when depth leads
    going down an agreeing lidar drop edge (no steps seen, heading within
    10 deg, edge within 0.4 m) places the edge.

    Both, DISAGREEING (glass the lidar reads through, a tilted landing it
    reads badly, a couch the camera reads as steps): with the map prior, the
    one the prior agrees with wins when only one does; otherwise -- no prior,
    or the prior agrees with both or neither -- the direction's leader, as
    when they agree. `agree` and `note` say so.

    RGB only nudges the heading of the chosen metric detection, by at most
    `rgb_weight` of the difference (a third of it going down), and only when
    it agrees within `rgb_agree_deg` (mod 180); with no metric detection it
    is reported as source "rgb" with no detection -- never a position. With
    the map prior, the result carries the offset to it (confirm / disagree)."""
    chosen, source, agree, note = None, "none", None, None
    ok = {s: d for d, s in ((lidar, "lidar"), (depth, "depth"))
          if d is not None and d.confidence >= min_metric_confidence}
    if len(ok) == 1:
        source, chosen = next(iter(ok.items()))
        if source == "depth":
            chosen = replace(chosen, confidence=chosen.confidence * depth_alone)
            note = "depth alone" if lidar is None else "depth alone (the lidar's detection is not confident)"
    elif len(ok) == 2:
        down = ok["depth"].direction == "down" or ok["lidar"].direction == "down"
        lead, other = ("depth", "lidar") if down else ("lidar", "depth")
        source = other if ok[other].confidence > ok[lead].confidence + 0.2 else lead
        agree = _metric_agree(ok["lidar"], ok["depth"])
        drop = ok["lidar"]
        # a bare lidar drop edge (no steps) and a depth flight are compared by
        # the edge alone below; they are not a disagreement for the prior to settle
        bare_drop = drop.steps_seen == 0 and not math.isfinite(drop.riser_m)
        if not agree and not bare_drop:
            note = f"lidar and depth disagree; {source} leads"
            if prior is not None:
                fits = {s: _prior_offset(d.edge_xy, d.heading_rad, d.riser_m, prior).agrees for s, d in ok.items()}
                if fits["lidar"] != fits["depth"]:
                    source = "lidar" if fits["lidar"] else "depth"
                    note = f"lidar and depth disagree; the map agrees with {source}"
                else:
                    note += " (the map agrees with " + ("both" if fits["lidar"] else "neither") + ")"
        chosen = ok[source]
        if (source == "depth" and chosen.direction == "down" and drop.direction == "down"
                and drop.steps_seen == 0
                and math.degrees(abs(math.atan2(math.sin(drop.heading_rad - chosen.heading_rad),
                                                math.cos(drop.heading_rad - chosen.heading_rad)))) <= 10.0
                and math.hypot(drop.edge_xy[0] - chosen.edge_xy[0], drop.edge_xy[1] - chosen.edge_xy[1]) <= 0.4):
            chosen = replace(chosen, edge_xy=drop.edge_xy, edge_line=drop.edge_line)
    rgb_heading = rgb.heading_rad if rgb is not None else None
    used = False
    if chosen is not None and rgb is not None and rgb.confidence > 0:
        diff = _heading_mod_pi_diff(chosen.heading_rad, rgb.heading_rad)
        if math.degrees(diff) <= rgb_agree_deg:
            # move towards RGB's line direction (mod pi), keep the metric sign
            target = rgb.heading_rad
            if math.cos(target - chosen.heading_rad) < 0:
                target += math.pi
            delta = math.atan2(math.sin(target - chosen.heading_rad), math.cos(target - chosen.heading_rad))
            k = rgb_weight * min(1.0, rgb.confidence / 0.5) * (1.0 if chosen.direction == "up" else 1.0 / 3.0)
            chosen = replace(chosen, heading_rad=math.atan2(math.sin(chosen.heading_rad + k * delta),
                                                            math.cos(chosen.heading_rad + k * delta)))
            used = True
    elif chosen is None and rgb is not None:
        source = "rgb"
    offset = None
    if chosen is not None and prior is not None:
        offset = _prior_offset(chosen.edge_xy, chosen.heading_rad, chosen.riser_m, prior)
        chosen = replace(chosen, prior_offset=offset)
    return FusedStairs(detection=chosen, source=source, rgb_heading_rad=rgb_heading, rgb_used=used,
                       prior_offset=offset, agree=agree, note=note)


def project_points(points_body: np.ndarray, intrinsics: CameraIntrinsics, mount: SensorMount,
                   body_roll_pitch: Sequence[float] = (0.0, 0.0)) -> np.ndarray:
    """Body-frame (gravity-aligned) points to pixels (u, v, depth); used by the
    tests to draw synthetic images, and handy for overlays."""
    from stair_detector import _level_body_rotation, rotation_rpy

    r_level_cam = _level_body_rotation(rotation_rpy(*body_roll_pitch)) @ mount.rotation()
    rel = np.asarray(points_body, float) - (_level_body_rotation(rotation_rpy(*body_roll_pitch))
                                            @ mount.translation())
    link = rel @ r_level_cam              # into the camera link frame (R^T p)
    opt = link @ OPTICAL_TO_LINK          # link -> optical (inverse of OPTICAL_TO_LINK)
    z = opt[:, 2]
    u = intrinsics.fx * opt[:, 0] / z + intrinsics.cx
    v = intrinsics.fy * opt[:, 1] / z + intrinsics.cy
    return np.column_stack([u, v, z])
