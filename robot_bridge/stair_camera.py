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

Cameras are an optional add-on: nothing here is required by the lidar path.
numpy only.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import List, Optional, Sequence, Tuple

import numpy as np

from stair_detector import (OPTICAL_TO_LINK, DetectorParams, PriorOffset, SensorMount, StairDetection, StairPrior,
                            _prior_offset)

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


def fuse(lidar: Optional[StairDetection], depth: Optional[StairDetection],
         rgb: Optional[RgbStairHint] = None, prior: Optional[StairPrior] = None, *,
         min_metric_confidence: float = 0.25, rgb_agree_deg: float = 8.0,
         rgb_weight: float = 0.25) -> FusedStairs:
    """The best detection of the frame, direction-weighted (module
    docstring). Going up -- or when only one metric source saw stairs --
    lidar beats depth unless depth is clearly more confident (by 0.2); going
    down, depth leads the same way, and when it does an agreeing lidar drop
    edge (no steps seen, heading within 10 deg, edge within 0.4 m) places the
    edge. RGB only nudges the heading of the chosen metric detection, by at
    most `rgb_weight` of the difference (a third of it going down), and only
    when it agrees within `rgb_agree_deg` (mod 180). With the map prior, the
    result carries the offset to it (confirm / disagree)."""
    chosen, source = None, "none"
    ok = {s: d for d, s in ((lidar, "lidar"), (depth, "depth"))
          if d is not None and d.confidence >= min_metric_confidence}
    if len(ok) == 1:
        source, chosen = next(iter(ok.items()))
    elif len(ok) == 2:
        down = ok["depth"].direction == "down" or ok["lidar"].direction == "down"
        lead, other = ("depth", "lidar") if down else ("lidar", "depth")
        source = other if ok[other].confidence > ok[lead].confidence + 0.2 else lead
        chosen = ok[source]
        drop = ok["lidar"]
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
                       prior_offset=offset)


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
